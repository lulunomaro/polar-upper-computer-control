// =============================================================================
//  gimbal_controller —— yaw/pitch 直连云台
//
//  迁移自 StandardRobotpp/application/gimbal/gimbal_yaw_pitch_direct.c
//
//  控制结构（和原实现一致的双环）：
//    角度环（外环）：目标角度 - 当前角度  ->  目标角速度
//    角速度环（内环）：目标角速度 - 实测角速度 ->  电机电压/电流
//
//  模式（对应原 GimbalMode_e）：
//    ZERO_FORCE  下档无力
//    INIT        上电校准（转到机械中值）
//    IMU         中档，角度控制
//    AUTO_AIM    上档，接收上位机自瞄目标
//    RC_ERR      遥控器掉线
//
//  自瞄子模式（对应原 GimbalAutoAimMode_e）：
//    SEARCHING   没锁定目标时，在 search_range 内以 search_velocity 正弦扫掠
//    TRACKING    锁定目标，跟随上位机给的绝对角
//
//  电机：GM6020 × 2，CAN2，ID 1(yaw) / 2(pitch)，电压控制 0x1FF 帧
//
//  ⚠️ 与实车 C 板代码的两处**关键差异**（都是实车出过事的点）：
//
//    1. 实车那份 fork 把 tracking 标志位的消费逻辑删掉了
//         - supervisory_computer_cmd.h 没声明 GetSCcmdtracking()
//         - 全工程零调用，aim_mode 稳态永远是 TRACKING
//         - 于是云台无条件跟随 GetScCmdGimbalAngle() 的任何值
//       本文件用 TargetGate 把 freshness / tracking / gimbal_valid /
//       数值范围全部判一遍，任一不满足就退回 SEARCHING。
//
//    2. 实车把上位机角度**直接**当 setpoint：
//         reference.yaw = loop_fp32_constrain(GetScCmdGimbalAngle(AX_YAW), -PI, PI)
//       阶跃 -> 角度环输出瞬间饱和到 13 rad/s -> 角速度环满电流 30000 =>
//       "丢目标后大幅度甩云台"。
//       本文件对参考角做 slew 限速（aim_max_slew_rad_s），
//       角度环误差恒小，不会再甩。
//
//  ⚠️ 符号自洽性（2026-09-21 台架两点标定 + 两次"抽搐"事故的结论）：
//      IMU pitch 增大 = 低头；GM6020 pitch 编码器增大 = 低头；原 C 固件同向。
//      于是三个环节的符号全部是 +1：
//          位置反馈 (+1) x 被控对象 (+1) x 输出 (+1) = 闭环负反馈
//      任何单独翻一个环节（例如只翻电机方向）都会把负反馈变成正反馈，
//      表现为"上电即满转矩抽搐"。因此本节点强制：
//          yaw_imu_sign = pitch_imu_sign = +1                  （严格 ±1，IMU 模式只准 +1）
//          yaw_output_sign / pitch_output_sign ∈ {+1, 0}       （-1 被拒绝）
//      其中输出符号的 0 是**台架单轴隔离**专用：该轴恒下发 0 力矩，
//      例如测 pitch 时设 yaw_output_sign=0（sentry_tuner/pitch_*_test.py
//      会 snapshot 原值并在 finally 里恢复；上车前必须回到 +1）。
//      想改"正=抬头"这种约定，只能在上游（自瞄）乘 -1，不能在这里翻。
//      详见 docs/PITCH_SIGN_CALIBRATION.md。
//
//  ⚠️ /sentry/command 的角度坐标系契约（自瞄作者必须按这个来）：
//      gimbal_yaw / gimbal_pitch 都是"启动锁存零位之后的相对角"，即
//          (IMU 原始角 - INIT 锁存的 IMU 零位)，单位 rad，符号与 IMU 一致
//          （pitch 正 = 低头，pitch 负 = 抬头）
//      这与原 C 板把 reference 直接喂给角度环的量**不是同一个坐标系**
//      （原车用 raw IMU + 限位加 angle_zero_for_imu 偏移）。
//      自瞄若按"原车 raw IMU"发，会稳定偏掉一个零位（实测 yaw≈0.02、
//      pitch≈0.63 rad），必须在自瞄侧减掉同一个零位，或者改发相对角。
//
//  ⚠️ 安全上电策略（本版本强制）：
//    1. enable_output 默认 false，节点启动后绝不自动出力；
//    2. require_arm_cycle 默认 true，必须先在下档看到有效遥控器，
//       才允许后续上/中档闭环；
//    3. MODE_RC_ERR / MODE_ERROR 与 ZERO_FORCE 一样归零；
//    4. 速度环默认使用 IMU 角速度，而不是 GM6020 的量化 rpm；
//    5. 初始 max_gimbal_torque 只给 10%，确认方向无误后再放大。
//
//  详见 docs/AIM_SAFETY.md
// =============================================================================
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <sentry_control/pid.hpp>
#include <sentry_control/target_gate.hpp>
#include <sentry_control/tunable.hpp>
#include <sentry_control/velocity_filter.hpp>
#include <sentry_control/travel_velocity.hpp>
#include <sentry_msgs/msg/attitude.hpp>
#include <sentry_msgs/msg/dji_motor_state_array.hpp>
#include <sentry_msgs/msg/gimbal_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <sentry_msgs/msg/motor_command_array.hpp>
#include <sentry_msgs/msg/remote_control.hpp>
#include <sentry_msgs/msg/sentry_command.hpp>

namespace sentry_control {

namespace {
// 力矩变化率限制：把本周期目标力矩限制在上一周期 ± max_delta 之内。
// 静摩擦大的轴（pitch 被炮管重力压死）上，力矩从 0 直接跳到 1 N·m 会让机构
// "攒力 → 挣脱 → 砸回" 地卡顿；限速率后任何激励都变成平滑上升。
[[nodiscard]] inline double slew_limited(double target, double prev, double max_delta) {
    if (!(max_delta > 0.0))
        return target;
    return std::clamp(target, prev - max_delta, prev + max_delta);
}

// 限速率的 dt 上限：一次调度抖动（例如 200ms 卡顿）不能变成
// "一次性授权跳满转矩"的通行证 —— 那正是台架上"攒力-挣脱-砸回"的激励源。
inline constexpr double kMaxSlewDt = 0.02;

// 原车 C 板的云台控制周期 1ms。遥控器增量式指令的灵敏度是按
// "每 1ms 一格"标定的（原 C: reference.pitch -= deadline(rc.ch)/SENSITIVITY，
// 1kHz 循环）；控制频率变了必须按实测 dt 归一化，否则 500Hz 下
// 摇杆速度会莫名其妙减半、2kHz 下翻倍。
inline constexpr double kCboardTickSec = 0.001;

// 速度超限必须**连续**超过这么久才锁存输出：单帧 CAN 抖动 / 一帧脏数据
// 不足以判定正反馈，而误锁存会让整车在比赛里直接瘫掉。
inline constexpr double kOverSpeedHoldSec = 0.05;

// pitch 编码器相对机械中值的合法范围哨兵 [rad]。
// 机械行程实测 1.28 rad（上 -0.736 / 下 +0.547），给到 1.5 rad
// 既不会误报，又能挡住"mid 配错 / 编码器跑到别的分支"这种整体错 2pi 的情况。
inline constexpr double kPitchEncoderSanityRad = 1.5;

// 遥控器原始通道死区，对应原 C 的
// fp32_deadline(Value, REMOTE_CONTROLLER_MIN/MAX_DEADLINE) = ±20：
// 死区内**直接归零**，而不是"减去死区"——后者在中位抖动时会持续
// 输出一个很小的指令，云台会缓慢漂移。
[[nodiscard]] inline double rc_deadband_apply(double v, double band) {
    if (!std::isfinite(v) || !std::isfinite(band) || band < 0.0)
        return 0.0;
    return (std::abs(v) <= band) ? 0.0 : v;
}

// 参考角绝不允许被非有限值污染：ref_ 一旦变成 NaN 会一直粘住，
// 而且 wrap_pi(NaN) == 0 会把 NaN 悄悄变成"转到正前方"。
[[nodiscard]] inline double finite_or(double v, double fallback) {
    return std::isfinite(v) ? v : fallback;
}

// wrap_pi / TargetGate 见 sentry_control/target_gate.hpp。
// 那边的 wrap_pi 用 std::remainder 并且**先挡非有限值**——
// 原 C 板 loop_fp32_constrain 的 while 循环遇到 +Inf 会死循环。
Pid::Gains make_gains(rclcpp::Node& n, const std::string& prefix,
                      double kp, double ki, double kd, double max_out, double max_iout) {
    Pid::Gains g;
    g.kp = n.declare_parameter(prefix + "_kp", kp);
    g.ki = n.declare_parameter(prefix + "_ki", ki);
    g.kd = n.declare_parameter(prefix + "_kd", kd);
    g.max_out = n.declare_parameter(prefix + "_max_out", max_out);
    g.max_iout = n.declare_parameter(prefix + "_max_iout", max_iout);
    g.d_cutoff_hz = n.declare_parameter(prefix + "_d_cutoff_hz", 50.0);
    return g;
}
}  // namespace

class GimbalControllerNode : public rclcpp::Node {
public:
    GimbalControllerNode() : Node("gimbal_controller") {
        can_bus_ = declare_parameter("can_bus", 2);
        yaw_id_ = declare_parameter("yaw_motor_id", 1);
        pitch_id_ = declare_parameter("pitch_motor_id", 2);
        control_rate_ = declare_parameter("control_rate", 1000.0);   // 原车云台 1ms

        // /sentry/gimbal/state 的发布频率。控制环仍然跑 control_rate_，
        // 但状态话题一直是 1kHz 发布。Python 侧的自瞄桥订阅它做零位换算，
        // 1000 个回调/秒白烧掉一整个核，实测把 iGPU 推理挤慢 ~1ms（~12fps）。
        // 底盘跟随只用 joint_yaw（纯编码器量、慢变量），250Hz 对它绽绽有余。
        // 设 <=0 可恢复“每次控制环都发”的旧行为。
        state_publish_rate_ = declare_parameter("state_publish_rate", 250.0);

        // ---- 上电安全门（默认全关）----
        enable_output_ = declare_parameter("enable_output", false);
        require_arm_cycle_ = declare_parameter("require_arm_cycle", true);
        // 仅台架：跳过遥控器在线/中档检查。默认 false，交付包绝不开启。
        bench_no_rc_ = declare_parameter("bench_no_rc", false);
        bench_init_at_current_position_ = declare_parameter("bench_init_at_current_position", false);
        // 台架模拟 SC 档位：仅 bench_no_rc=true 时生效；-1=不用（正常/交付必须 -1），
        // 0/1/2/3 分别模拟 SC 上/中/下档。用于**遥控器没电**时验证"上档=自瞄"链路。
        bench_sw_sc_ = declare_parameter("bench_sw_sc", -1);
        feedback_timeout_sec_ = declare_parameter("feedback_timeout_sec", 0.10);
        max_abs_feedback_vel_ = declare_parameter("max_abs_feedback_vel", 20.0);
        // 输出力矩变化率限制 [N·m/s]（0 = 不限速，仅调试用）
        max_torque_slew_ = declare_parameter("max_torque_slew_nm_s", 4.0);
        // ⚠️ 必须分轴：pitch 被炮管重力压在止点上，"缓慢起步"（4 N·m/s 级）才不会
        //    攒力-挣脱-砸回；而 yaw 几乎没有摩擦（0.2 N·m 就能到 3 rad/s），
        //    反而需要"快速刹车" —— 实测 4 N·m/s 时从 +0.5 反到 -1.0 要 0.375s，
        //    这 0.375s 里 yaw 已经冲出去 1.1 rad，必然超调。
        yaw_max_torque_slew_ = declare_parameter("yaw_max_torque_slew_nm_s", 20.0);
        // yaw 静摩擦补偿 [N·m]：轴"有误差但几乎不动"时补一个固定方向的力矩，
        // 主动帮它脱开，避免 PID 慢慢攒到脱开瞬间冲过头（实测 5 次里有 1 次）。
        // 0 = 关闭。gates：|yaw_err| > 0.01 rad 且 |yaw_vel| < 0.1 rad/s。
        yaw_stiction_nm_ = declare_parameter("yaw_stiction_nm", 0.0);
        // pitch 重力前馈：tau_ff = cos_coef*cos(theta) + sin_coef*sin(theta)
        // 系数 0 = 关闭。用慢速开环斜坡辨识（sentry_tuner/pitch_gravity_id.py）。
        pitch_gravity_ff_cos_ = declare_parameter("pitch_gravity_ff_cos", 0.0);
        pitch_gravity_ff_sin_ = declare_parameter("pitch_gravity_ff_sin", 0.0);
        init_timeout_sec_ = declare_parameter("init_timeout_sec", 1.5);
        arm_hold_sec_ = declare_parameter("arm_hold_sec", 0.25);
        velocity_feedback_source_ =
            declare_parameter("velocity_feedback_source", std::string("imu"));
        angle_feedback_source_ =
            declare_parameter("angle_feedback_source", std::string("imu"));
        motor_velocity_filter_sec_ = declare_parameter("motor_velocity_filter_sec", 0.0);
        if (!std::isfinite(motor_velocity_filter_sec_) || motor_velocity_filter_sec_ < 0.0 ||
            motor_velocity_filter_sec_ > 0.1)
            throw std::invalid_argument("motor_velocity_filter_sec must be in [0, 0.1]");
        yaw_imu_sign_ = declare_parameter("yaw_imu_sign", 1.0);
        pitch_imu_sign_ = declare_parameter("pitch_imu_sign", 1.0);
        yaw_output_sign_ = declare_parameter("yaw_output_sign", 1.0);
        pitch_output_sign_ = declare_parameter("pitch_output_sign", 1.0);
        debug_feedback_ = declare_parameter("debug_feedback", true);
        if (velocity_feedback_source_ != "imu" && velocity_feedback_source_ != "motor") {
            throw std::invalid_argument(
                "velocity_feedback_source must be 'imu' or 'motor'");
        }
        if (angle_feedback_source_ != "imu" && angle_feedback_source_ != "motor") {
            throw std::invalid_argument(
                "angle_feedback_source must be 'imu' or 'motor'");
        }
        // 外环和内环必须处于同一个坐标系。禁止再使用“电机角 + IMU 角速度”
        // 这种混合反馈；实车已经因此出现过正反馈抽搐。
        if (angle_feedback_source_ != velocity_feedback_source_) {
            throw std::invalid_argument(
                "angle_feedback_source and velocity_feedback_source must match");
        }
        armed_ = !require_arm_cycle_;

        yaw_mid_ = declare_parameter("yaw_mid", -0.500);
        yaw_travel_limit_enabled_ = declare_parameter("yaw_travel_limit_enabled", false);
        yaw_lower_limit_ = declare_parameter("yaw_lower_limit", -0.7853981633974483);
        yaw_upper_limit_ = declare_parameter("yaw_upper_limit", 0.7853981633974483);
        if (yaw_travel_limit_enabled_ &&
            (!std::isfinite(yaw_lower_limit_) || !std::isfinite(yaw_upper_limit_) ||
             yaw_lower_limit_ >= 0.0 || yaw_upper_limit_ <= 0.0 ||
             yaw_upper_limit_ - yaw_lower_limit_ > 1.5707963267948966 ||
             angle_feedback_source_ != "motor"))
            throw std::invalid_argument(
                "yaw travel limits require motor feedback, include zero and span at most 90 degrees");
        pitch_mid_ = declare_parameter("pitch_mid", 2.732);
        pitch_upper_ = declare_parameter("pitch_upper_limit", 0.24);
        pitch_lower_ = declare_parameter("pitch_lower_limit", -0.66);

        rc_deadband_ = declare_parameter("rc_deadband", 20.0);
        mouse_sensitivity_ = declare_parameter("mouse_sensitivity", 200000.0);
        rc_sensitivity_ = declare_parameter("rc_sensitivity", 100000.0);
        rc_reference_max_lead_rad_ = declare_parameter("rc_reference_max_lead_rad", 0.12);
        rc_yaw_angle_max_out_ = declare_parameter("rc_yaw_angle_max_out", 2.2);

        // ---- 自瞄搜索扫描 ----
        // search_velocity 是扫描的**峰值角速度** (rad/s)，search_range 是半幅 (rad)。
        // 旧版把它当"相位速率"用 (0.015)，峰值角速度只有 search_range*0.015 ≈ 0.018 rad/s，
        // 10 秒才动 10 度，等于不扫描。
        // ⚠️ 下面所有 declare_parameter 的默认值都**必须与
        //    sentry_bringup/config/sentry.yaml 里的保守值一致**。
        //    一旦 yaml 因为任何原因没加载（节点名拼错 / ros2 run 直接起 /
        //    launch 漏了参数文件），代码默认值就是最后一道安全余量，
        //    绝不允许比 yaml 更激进。调参只改 yaml，不要放代码默认值。
        search_velocity_ = declare_parameter("search_velocity", 0.5);      // yaml: 0.5
        search_range_ = declare_parameter("search_range", 0.9);            // yaml: 0.9
        search_hold_sec_ = declare_parameter("search_hold_sec", 1.0);      // yaml: 1.0
        // 360° 连续扫描的转向（+1/-1）；哨兵搜索应该是缓慢自转扫一圈，
        // 而不是在丢失点附近 ±search_range 来回摆（那样永远扫不到背后）。
        search_spin_sign_ = declare_parameter("search_spin_sign", 1.0);
        // 安全默认：与 yaml 一致取 0.05 N·m（≈ 原满量程 2.223 的 2.2%）。
        // 方向/符号验证通过后，由 yaml 或 ros2 param set 放大。
        max_gimbal_torque_ = declare_parameter("max_gimbal_torque", 0.05);   // yaml: 0.05
        command_timeout_sec_ = declare_parameter("command_timeout_sec", 0.3);

        // ---- 参数自检（必须在任何输出之前把明显错误挡掉）----
        // 1) 灵敏度 / 死区：0 或负数会把摇杆值变成 ±Inf，
        //    而 Inf 经 clamp 会变成"顶死限位"（不是安全归零）。
        require_positive(rc_sensitivity_, "rc_sensitivity");
        require_positive(mouse_sensitivity_, "mouse_sensitivity");
        if (!std::isfinite(rc_reference_max_lead_rad_) ||
            rc_reference_max_lead_rad_ <= 0.0 || rc_reference_max_lead_rad_ > 1.0)
            throw std::invalid_argument("rc_reference_max_lead_rad 必须在 (0,1] rad");
        if (!std::isfinite(rc_yaw_angle_max_out_) ||
            rc_yaw_angle_max_out_ <= 0.0 || rc_yaw_angle_max_out_ > (bench_init_at_current_position_ ? 33.51 : 3.0))
            throw std::invalid_argument("rc_yaw_angle_max_out exceeds the active profile speed range");
        // 上游交付包把 max_gimbal_torque 当成"最后一道电流闸门"，
        // 0 / 负数会让云台完全无力（而且 clamp(x,-0,0) 恒为 0）。
        require_positive(max_gimbal_torque_, "max_gimbal_torque");
        if (max_gimbal_torque_ > 2.223)
            throw std::invalid_argument("max_gimbal_torque 不能超过 GM6020 满量程 2.223 N·m");
        if (!std::isfinite(rc_deadband_) || rc_deadband_ < 0.0)
            throw std::invalid_argument("rc_deadband 必须是有限的非负数");
        // 2) pitch 数值限位必须有序（lower < upper）。
        //    写反了会让 std::clamp 的 lo > hi -> 未定义行为 / 卡在某一端。
        if (!std::isfinite(pitch_lower_) || !std::isfinite(pitch_upper_) ||
            !(pitch_lower_ < pitch_upper_))
            throw std::invalid_argument("pitch_lower_limit 必须小于 pitch_upper_limit");
        if (!std::isfinite(yaw_mid_) || !std::isfinite(pitch_mid_))
            throw std::invalid_argument("yaw_mid / pitch_mid 必须是有限值");
        // Encoder-only camera bench probes hold the measured pose on entry. They must
        // never move to the sentry's INIT reference or redefine the mechanical mid.
        camera_output_lease_sec_ = declare_parameter("camera_output_lease_sec", 600.0);
        if (!std::isfinite(camera_output_lease_sec_) || camera_output_lease_sec_ < 1.0 || camera_output_lease_sec_ > 600.0)
            throw std::invalid_argument("camera output lease must be within [1, 600] seconds");
        params_.on("camera_output_lease_sec", [](const rclcpp::Parameter&) {
            throw std::runtime_error("camera output lease requires a node restart");
        });
        if (bench_init_at_current_position_ &&
            (!yaw_travel_limit_enabled_ || angle_feedback_source_ != "motor" ||
             max_gimbal_torque_ > 2.223 || pitch_lower_ >= 0.0 || pitch_upper_ <= 0.0 ||
             pitch_upper_ - pitch_lower_ > 1.5707963267948966))
            throw std::invalid_argument("bench pose initialization requires bounded low-output motor feedback");
        // 3) 符号自洽性（今天两次"抽搐"事故的根因，详见文件头）
        enforce_sign_convention();

        // ---- 自瞄目标安全门（详见 include/sentry_control/target_gate.hpp）----
        TargetGateParams gp;
        gp.timeout_sec = command_timeout_sec_;
        gp.max_slew_rad_s = declare_parameter("aim_max_slew_rad_s", 6.0);          // yaml: 6.0
        // ---- 参考角速度前馈（"锁得死"的关键）----
        // 纯 P 角度环必须"先有误差才产生速度"，跟匀速目标时稳态滞后 ≈ ω/Kp。
        // 2026-09-22 R4 实测：|err| ≈ 0.185*|ω_target|，83% 与 ω 同号 -> 正是这种滞后。
        // 把参考角的实际变化率**直接加到速度环目标**上，误差只负责修残差。
        // 默认 0 = 完全关闭（行为与改动前一致），交付前由 yaml/台架打开验证。
        // 新捕获后的"慢速逼近"参考限速 [rad/s]。
        // 2026-09-22 实测：确认通过后参考角直接跳到目标，实际角以
        // yaw_angle_max_out(3rad/s) 全速追，ref 能领先 yaw 77° -> 用户看到的"甩头"。
        // 限制的是**参考角速度**（不是误差），所以云台会平滑地转过去。
        aim_reacq_slew_rad_s_ = declare_parameter("aim_reacq_slew_rad_s", 1.0);
        aim_ff_vel_gain_ = declare_parameter("aim_ff_vel_gain", 0.0);      // 上游 ff_v 前馈增益(0=关)
        aim_ff_deriv_gain_ = declare_parameter("aim_ff_deriv_gain", 0.0);  // 本地数值微分前馈(默认关)
        aim_ff_timeout_sec_ = declare_parameter("aim_ff_timeout_sec", 0.20);
        aim_ff_vel_limit_ = declare_parameter("aim_ff_vel_limit", 2.0);    // FF 项幅值上限 [rad/s]
        aim_ff_window_sec_ = declare_parameter("aim_ff_window_sec", 0.02); // 差分窗口 [s]
        // ⚠️ 必须低通：参考角每 ~41ms（相机 24fps）才跳一次，窗口差分是
        //    "0 与大值交替"的方波；直接当前馈用会在靶不动时把检测抖动
        //    放大成云台左右摆动（2026-09-22 台架实测到的现象）。
        aim_ff_filter_sec_ = declare_parameter("aim_ff_filter_sec", 0.10);  // 一阶低通时间常数 [s]
        gp.max_slew_pitch_rad_s =
            declare_parameter("aim_max_slew_pitch_rad_s", 3.0);                    // yaml: 3.0
        gp.yaw_limit_rad = declare_parameter("aim_yaw_limit_rad", 4.0);
        gp.pitch_limit_rad = declare_parameter("aim_pitch_limit_rad", 1.40);
        gate_.set_params(gp);

        // ⚠️ max_out / max_iout 的代码默认值同样必须与 yaml 的"首轮保守值"
        //    一致（原来是满量程 2.223 / 积分 0.89~1.63，比 yaml 大 44 倍，
        //    yaml 一旦没加载就等于没有限幅）。调参只改 yaml。
        g_["yaw_angle"] = make_gains(*this, "yaw_angle", 15.0, 0.008, 0.15, 2.2, 0.1);   // yaml 2.2 / 0.1
        g_["pitch_angle"] = make_gains(*this, "pitch_angle", 15.0, 0.01, 0.3, 15.0, 0.2); // yaml 15.0 / 0.2
        g_["yaw_velocity"] =
            make_gains(*this, "yaw_velocity", 1.48200, 1.4820e-4, 7.4100e-5, 0.05, 0.02);  // yaml 0.05 / 0.02
        g_["pitch_velocity"] =
            make_gains(*this, "pitch_velocity", 0.237120, 1.48200e-3, 2.74170e-3, 0.05, 0.03);  // yaml 0.05 / 0.03
        apply_all_gains();

        // ---- 参数热更新 ----
        // 注意：回调里 get_parameter() 拿到的是旧值，必须用回调带进来的 p
        for (const char* grp : {"yaw_angle", "yaw_velocity", "pitch_angle", "pitch_velocity"}) {
            const std::string g{grp};
            bind_gain(g + "_kp", g, &g_[g].kp);
            bind_gain(g + "_ki", g, &g_[g].ki);
            bind_gain(g + "_kd", g, &g_[g].kd);
            bind_gain(g + "_max_out", g, &g_[g].max_out);
            bind_gain(g + "_max_iout", g, &g_[g].max_iout);
        }
        params_.on("rc_reference_max_lead_rad", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v <= 0.0 || v > 1.0)
                throw std::invalid_argument("rc_reference_max_lead_rad 必须在 (0,1] rad");
            rc_reference_max_lead_rad_ = v;
        });
        params_.on("rc_yaw_angle_max_out", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v <= 0.0 || v > (bench_init_at_current_position_ ? 33.51 : 3.0))
                throw std::invalid_argument("rc_yaw_angle_max_out exceeds the active profile speed range");
            rc_yaw_angle_max_out_ = v;
        });
        // ⚠️ mid / 限位都是"相对启动锁存零位 + 电机单圈角"的量：
        //    改 mid 会让已锁存的 IMU 零位与限位不再对应（必须重启 +
        //    重新 INIT 才自洽），所以这里只改值并强烈警告。
        params_.on("yaw_mid", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v))
                throw std::invalid_argument("yaw_mid 必须是有限值");
            yaw_mid_ = v;
            RCLCPP_WARN(get_logger(),
                        "yaw_mid 已改为 %.4f：IMU 零位与限位对应关系已失效，"
                        "请重启节点并重新 INIT",
                        v);
        });
        for (const auto* name : {"yaw_travel_limit_enabled", "yaw_lower_limit", "yaw_upper_limit",
                                 "bench_init_at_current_position"})
            params_.on(name, [](const rclcpp::Parameter&) {
                throw std::runtime_error("yaw travel limits require a node restart");
            });
        params_.on("pitch_mid", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v))
                throw std::invalid_argument("pitch_mid 必须是有限值");
            pitch_mid_ = v;
            RCLCPP_WARN(get_logger(),
                        "pitch_mid 已改为 %.4f：IMU 零位与限位对应关系已失效，"
                        "请重启节点并重新 INIT",
                        v);
        });
        params_.on("pitch_upper_limit", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || !(pitch_lower_ < v))
                throw std::invalid_argument("pitch_upper_limit 必须有限且大于 pitch_lower_limit");
            pitch_upper_ = v;
        });
        params_.on("pitch_lower_limit", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || !(v < pitch_upper_))
                throw std::invalid_argument("pitch_lower_limit 必须有限且小于 pitch_upper_limit");
            pitch_lower_ = v;
        });
        params_.on("enable_output", [this](const rclcpp::Parameter& p) {
            const bool v = p.as_bool();
            // ⚠️ 故障锁存**只能**靠"回到下档保持 arm_hold_sec_"复位。
            //    以前这里无条件写 fault_latched_ = false，于是超速锁存 /
            //    INIT 超时锁存可以被一次 param set 静默解除 —— 等于把
            //    "必须回下档才能复位"这道人工确认检查删掉了。
            //    只在**落闸**（false）时才清故障：那是明确的"把车放下"动作。
            if (v && fault_latched_) {
                throw std::runtime_error(
                    "故障锁存中，拒绝直接 enable_output=true。"
                    "请先 enable_output=false（落闸），或回到遥控器下档保持后复位");
            }
            enable_output_ = v;
            if (v)
                camera_output_start_ = std::chrono::steady_clock::now();
            armed_ = enable_output_ && !require_arm_cycle_;
            if (!v) {
                fault_latched_ = false;   // 落闸 = 明确的人工确认
                over_speed_elapsed_ = 0.0;
            }
            reset_pids();
        });
        params_.on("require_arm_cycle", [this](const rclcpp::Parameter& p) {
            require_arm_cycle_ = p.as_bool();
            armed_ = enable_output_ && !require_arm_cycle_;
        });
        params_.on("bench_sw_sc", [this](const rclcpp::Parameter& p) { bench_sw_sc_ = p.as_int(); });
        params_.on("bench_no_rc", [this](const rclcpp::Parameter& p) {
            bench_no_rc_ = p.as_bool();
            if (!bench_no_rc_)
                bench_sw_sc_ = -1;
            if (!bench_no_rc_)
                armed_ = false;
            RCLCPP_WARN(get_logger(), "bench_no_rc=%s（仅限台架）",
                        bench_no_rc_ ? "true" : "false");
        });
        params_.on("max_abs_feedback_vel", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            // ⚠️ 这个门限必须**高于车辆正常工作时能达到的最大惯性角速度**
            //    （小陀螺 yaw 速率 / 自瞄快速跟踪），否则正常动作会被
            //    误判成正反馈而锁死输出。
            if (!std::isfinite(v) || v < 0.5 || v > 100.0)
                throw std::invalid_argument("max_abs_feedback_vel out of range [0.5, 100]");
            max_abs_feedback_vel_ = v;
        });
        params_.on("feedback_timeout_sec", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v <= 0.0 || v > 1.0)
                throw std::invalid_argument("feedback_timeout_sec 必须在 (0, 1] 内");
            feedback_timeout_sec_ = v;
        });
        params_.on("init_timeout_sec", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v <= 0.0 || v > 10.0)
                throw std::invalid_argument("init_timeout_sec out of range");
            init_timeout_sec_ = v;
        });
        params_.on("arm_hold_sec", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v < 0.1 || v > 2.0)
                throw std::invalid_argument("arm_hold_sec out of range");
            arm_hold_sec_ = v;
        });
        // 反馈源禁止热切换；切换必须重启节点，避免旧 PID 状态跨坐标系。
        params_.on("angle_feedback_source", [](const rclcpp::Parameter&) {
            throw std::runtime_error("angle_feedback_source 需要重启节点才能修改");
        });
        params_.on("velocity_feedback_source", [](const rclcpp::Parameter&) {
            throw std::runtime_error("velocity_feedback_source 需要重启节点才能修改");
        });
        params_.on("motor_velocity_filter_sec", [](const rclcpp::Parameter&) {
            throw std::runtime_error("motor_velocity_filter_sec requires a node restart");
        });
        // ⚠️ 四个符号参数**不允许单独翻**：位置环、速度环、被控对象三者的
        //    符号已经用两点标定实测过（见 docs/PITCH_SIGN_CALIBRATION.md），
        //    任何一个人为改动都会让负反馈变正反馈 -> 上电即抽搐。
        //    改这里之前先读文件头的"符号自洽性"说明。
        params_.on("yaw_imu_sign", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            enforce_unit_sign(v, "yaw_imu_sign");
            yaw_imu_sign_ = v;
            enforce_sign_convention();
        });
        params_.on("pitch_imu_sign", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            enforce_unit_sign(v, "pitch_imu_sign");
            pitch_imu_sign_ = v;
            enforce_sign_convention();
        });
        params_.on("yaw_output_sign", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            enforce_axis_sign(v, "yaw_output_sign");
            yaw_output_sign_ = v;
            enforce_sign_convention();
        });
        params_.on("pitch_output_sign", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            enforce_axis_sign(v, "pitch_output_sign");
            pitch_output_sign_ = v;
            enforce_sign_convention();
        });
        // 力矩变化率限制 + pitch 重力前馈：台架辨识/调参要走热更新
        params_.on("max_torque_slew_nm_s", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            // ⚠️ 这里必须校验：slew_limited 在 max_delta <= 0（含 NaN）时
            //    直接返回 target，等于**静默关掉限速率**。所以只允许
            //    有限非负数，并且 0（显式关闭）要打日志。
            if (!std::isfinite(v) || v < 0.0)
                throw std::invalid_argument("max_torque_slew_nm_s 必须是有限的非负数");
            max_torque_slew_ = v;
            if (v == 0.0)
                RCLCPP_WARN(get_logger(),
                            "max_torque_slew_nm_s=0：力矩变化率限制已关闭（仅限诊断！）");
        });
        params_.on("yaw_stiction_nm", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v < 0.0 || v > 1.0)
                throw std::invalid_argument("yaw_stiction_nm 必须在 [0,1] N·m");
            yaw_stiction_nm_ = v;
        });
        params_.on("yaw_max_torque_slew_nm_s", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v < 0.0)
                throw std::invalid_argument("yaw_max_torque_slew_nm_s 必须是有限的非负数");
            yaw_max_torque_slew_ = v;
        });
        params_.on("pitch_gravity_ff_cos", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v))
                throw std::invalid_argument("pitch_gravity_ff_cos 必须是有限值");
            pitch_gravity_ff_cos_ = v;
        });
        params_.on("pitch_gravity_ff_sin", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v))
                throw std::invalid_argument("pitch_gravity_ff_sin 必须是有限值");
            pitch_gravity_ff_sin_ = v;
        });
        params_.on("search_velocity", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v < 0.0)
                throw std::invalid_argument("search_velocity 必须是有限的非负数");
            search_velocity_ = v;
        });
        params_.on("search_range", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            // search_phase_step 用 |amplitude| 做分母；0 会让扫描停摆，
            // 这里直接挡住（想停扫就把 search_velocity 设 0）。
            if (!std::isfinite(v) || v <= 0.0)
                throw std::invalid_argument("search_range 必须是有限正数");
            search_range_ = v;
        });
        params_.on("search_hold_sec", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v < 0.0)
                throw std::invalid_argument("search_hold_sec 必须是有限的非负数");
            search_hold_sec_ = v;
        });
        params_.on("max_gimbal_torque", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (bench_init_at_current_position_ && (!std::isfinite(v) || v > 2.223))
                throw std::invalid_argument("camera bench output cap cannot exceed 2.223");
            if (!std::isfinite(v) || v <= 0.0 || v > 2.223)
                throw std::invalid_argument("max_gimbal_torque out of range (0, 2.223]");
            max_gimbal_torque_ = v;
            reset_pids();
        });
        params_.on("command_timeout_sec", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            // 0 / 负数 = 任何目标都判 stale；过大的值 = 永远新鲜，
            // 会朝已经不存在的旧目标顶。限制在 (0, 5]。
            if (!std::isfinite(v) || v <= 0.0 || v > 5.0)
                throw std::invalid_argument("command_timeout_sec 必须在 (0, 5] 内");
            command_timeout_sec_ = v;
            auto gp = gate_.params();
            gp.timeout_sec = command_timeout_sec_;
            gate_.set_params(gp);
        });
        // ⚠️ 参考角限速率 <= 0 会让 slew_toward 变成"原地不动"——
        //    云台看起来"没反应"，非常难查。所以必须为正数。
        params_.on("aim_max_slew_rad_s", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v <= 0.0 || v > 100.0)
                throw std::invalid_argument("aim_max_slew_rad_s 必须在 (0, 100] 内");
            auto gp = gate_.params();
            gp.max_slew_rad_s = v;
            gate_.set_params(gp);
        });
        params_.on("aim_max_slew_pitch_rad_s", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v <= 0.0 || v > 100.0)
                throw std::invalid_argument("aim_max_slew_pitch_rad_s 必须在 (0, 100] 内");
            auto gp = gate_.params();
            gp.max_slew_pitch_rad_s = v;
            gate_.set_params(gp);
        });
        params_.on("aim_yaw_limit_rad", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v <= 0.0)
                throw std::invalid_argument("aim_yaw_limit_rad 必须是有限正数");
            auto gp = gate_.params();
            gp.yaw_limit_rad = v;
            gate_.set_params(gp);
        });
        params_.on("aim_pitch_limit_rad", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v <= 0.0)
                throw std::invalid_argument("aim_pitch_limit_rad 必须是有限正数");
            auto gp = gate_.params();
            gp.pitch_limit_rad = v;
            gate_.set_params(gp);
        });

        // ⚠️ 每个 declare_parameter 都必须配一条 params_.on(...) 才能被
        //    ros2 param set 热更新 —— 只 declare 不绑回调时，set 只改 ROS 参数，
        //    成员变量还是初值（2026-09-22 前馈第一次台架验证就踩了这个坑：
        //    set 成 1.0 但实际仍按 0.0 跑，数据上与关闭时完全一致）。
        params_.on("search_spin_sign", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || std::abs(v) < 0.5)
                throw std::invalid_argument("search_spin_sign 必须是 ±1 量级的非零有限数");
            search_spin_sign_ = (v < 0.0) ? -1.0 : 1.0;
        });
        params_.on("aim_ff_vel_gain", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v < 0.0 || v > 2.0)
                throw std::invalid_argument("aim_ff_vel_gain 必须在 [0, 2] 内");
            aim_ff_vel_gain_ = v;
        });
        params_.on("aim_reacq_slew_rad_s", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v <= 0.0 || v > 100.0)
                throw std::invalid_argument("aim_reacq_slew_rad_s 必须在 (0, 100] 内");
            aim_reacq_slew_rad_s_ = v;
        });
        params_.on("aim_ff_deriv_gain", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v < 0.0 || v > 2.0)
                throw std::invalid_argument("aim_ff_deriv_gain 必须在 [0, 2] 内");
            aim_ff_deriv_gain_ = v;
        });
        params_.on("aim_ff_timeout_sec", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v <= 0.0 || v > 2.0)
                throw std::invalid_argument("aim_ff_timeout_sec 必须在 (0, 2] 内");
            aim_ff_timeout_sec_ = v;
        });
        params_.on("aim_ff_vel_limit", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v < 0.0 || v > 20.0)
                throw std::invalid_argument("aim_ff_vel_limit 必须在 [0, 20] 内（0=不限幅）");
            aim_ff_vel_limit_ = v;
        });
        params_.on("aim_ff_window_sec", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v <= 0.0 || v > 1.0)
                throw std::invalid_argument("aim_ff_window_sec 必须在 (0, 1] 内");
            aim_ff_window_sec_ = v;
        });
        params_.on("aim_ff_filter_sec", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v < 0.0 || v > 2.0)
                throw std::invalid_argument("aim_ff_filter_sec 必须在 [0, 2] 内");
            aim_ff_filter_sec_ = v;
        });

        // 上游视线角速度前馈（由桥把 /auto_aim/ff_v 换算到控制坐标系）
        ff_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
            "/sentry/aim_ff", rclcpp::QoS(10).best_effort(),
            [this](const std_msgs::msg::Float64MultiArray& m) {
                if (m.data.size() < 2)
                    return;
                if (!std::isfinite(m.data[0]) || !std::isfinite(m.data[1]))
                    return;
                ff_yaw_vel_ = static_cast<double>(m.data[0]);
                ff_pitch_vel_ = static_cast<double>(m.data[1]);
                ff_stamp_ = now();
                ff_valid_ = true;
            });

        cmd_pub_ = create_publisher<sentry_msgs::msg::MotorCommandArray>(
            "/sentry/gimbal/motor_commands", rclcpp::QoS(10));
        state_pub_ = create_publisher<sentry_msgs::msg::GimbalState>(
            "/sentry/gimbal/state", rclcpp::SensorDataQoS());

        motor_sub_ = create_subscription<sentry_msgs::msg::DjiMotorStateArray>(
            "/sentry/motors", rclcpp::SensorDataQoS(),
            [this](sentry_msgs::msg::DjiMotorStateArray::SharedPtr m) { on_motors(*m); });
        attitude_sub_ = create_subscription<sentry_msgs::msg::Attitude>(
            "/sentry/attitude", rclcpp::SensorDataQoS(),
            [this](sentry_msgs::msg::Attitude::SharedPtr m) {
                attitude_ = *m;
                attitude_stamp_ = now();
            });
        rc_sub_ = create_subscription<sentry_msgs::msg::RemoteControl>(
            "/sentry/remote_control", rclcpp::SensorDataQoS(),
            [this](sentry_msgs::msg::RemoteControl::SharedPtr m) {
                rc_stamp_ = now();
                // 单帧 online=false 不能立刻清 arm；保留最后一帧有效遥控器数据，
                // 由 rc_online() 的 0.3s 超时决定是否真的掉线。
                if (m->online) {
                    rc_ = *m;
                    rc_valid_stamp_ = rc_stamp_;
                }
            });
        // ⚠️ QoS：必须 best_effort（与 chassis_controller 一致）。
        //    /sentry/command 的发布者是**外部自瞄/决策程序**（本仓库里没有
        //    发布端）。ROS 2 的兼容规则是"订阅端可靠性子集"：
        //        发布 RELIABLE   + 订阅 best_effort -> 可以通信
        //        发布 best_effort + 订阅 best_effort -> 可以通信
        //        发布 best_effort + 订阅 RELIABLE    -> **完全收不到，且不报错**
        //    自瞄侧用 Python 的 qos_profile_sensor_data（或显式 BEST_EFFORT）
        //    非常常见，那样 RELIABLE 订阅会静默失联，表现为"自瞄给了目标
        //    但云台不动"，是最难查的一类故障。
        //    命令本来就是周期性数据流，丢几帧无害（还有 command_timeout_sec
        //    兜底：超时就退回搜索），所以这里用 best_effort 对两种发布端都兼容。
        command_sub_ = create_subscription<sentry_msgs::msg::SentryCommand>(
            "/sentry/command", rclcpp::QoS(10).best_effort(),
            [this](sentry_msgs::msg::SentryCommand::SharedPtr m) {
                command_ = *m;
                command_stamp_ = now();
                // ⚠️ 这里**绝对不要**把 NaN/Inf "修" 成 0。
                //    0 rad 是一个合法角度（正前方），把 NaN 改成 0 等于
                //    "命令云台转向正前方" —— 这正是实车上"丢目标后云台乱甩"
                //    的成因之一。正确做法是把这一帧整体判为无效，
                //    由状态机退回 SEARCHING（见 docs/AIM_SAFETY.md）。
                if (!std::isfinite(command_.gimbal_yaw) ||
                    !std::isfinite(command_.gimbal_pitch)) {
                    command_.gimbal_valid = false;
                }
            });

        tuner_.init(this, "gimbal");
        params_.install();

        timer_ = create_wall_timer(
            std::chrono::duration<double>(1.0 / control_rate_), [this] { control_loop(); });
        last_time_ = std::chrono::steady_clock::now();

        RCLCPP_INFO(get_logger(), "gimbal_controller 就绪：%.0f Hz，pitch 限位 [%.2f, %.2f]",
                    control_rate_, pitch_lower_, pitch_upper_);
        RCLCPP_INFO(get_logger(),
                    "支持热更新： ros2 param set /gimbal_controller yaw_angle_kp <值>");
        RCLCPP_WARN(get_logger(),
                    "安全门：enable_output=%s, require_arm_cycle=%s, "
                    "velocity_feedback_source=%s, max_torque=%.4f N·m",
                    enable_output_ ? "true" : "false",
                    require_arm_cycle_ ? "true" : "false",
                    velocity_feedback_source_.c_str(), max_gimbal_torque_);
    }

private:
    void on_motors(const sentry_msgs::msg::DjiMotorStateArray& msg) {
        const double stamp = std::chrono::duration<double>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        for (const auto& m : msg.motors) {
            if (m.can_bus != can_bus_)
                continue;
            // ⚠️ 必须检查 online。没有这个判断时，只要消息里出现该 ID
            //    就认为反馈有效；一旦 CAN 反馈丢失，angle/velocity 恒为 0
            //    而 valid_ 仍为 true → 角度环误差恒定 → 满输出顶限位。
            // ⚠️ 必须校验 motor_type：CAN2 上 GM6020 id1/2 与 M3508 id1/2 ID 重复。
            //    只按 ID 过滤时，列表里排在前面的 friction_l/r 会先写入，
            //    但 gimbal 排在后面反而"侥幸"覆盖回来 —— 依赖数组顺序，不可靠。
            if (m.motor_type != sentry_msgs::msg::DjiMotorState::TYPE_M6020)
                continue;

            // 电机反馈也要打时间戳：online 标志可能是最后一次为 true 的
            // 陈旧值（bridge / 串口掉了以后没人来改它）。
            motor_stamp_ = now();

            // online 与 NaN 双重检查（RMCS 约定：NaN = 无效）
            if (m.motor_id == static_cast<uint8_t>(yaw_id_)) {
                const bool ok = m.online && std::isfinite(m.angle) && std::isfinite(m.velocity);
                yaw_valid_ = ok;
                yaw_vel_motor_ = yaw_velocity_filter_.update(m.velocity, stamp, ok,
                                                            motor_velocity_filter_sec_);
                if (ok) {
                    yaw_angle_motor_ = m.angle;
                    yaw_vel_motor_raw_ = m.velocity;
                }
            } else if (m.motor_id == static_cast<uint8_t>(pitch_id_)) {
                const bool ok = m.online && std::isfinite(m.angle) && std::isfinite(m.velocity);
                pitch_valid_ = ok;
                pitch_vel_motor_ = pitch_velocity_filter_.update(m.velocity, stamp, ok,
                                                                motor_velocity_filter_sec_);
                if (ok) {
                    pitch_angle_motor_ = m.angle;
                    pitch_vel_motor_raw_ = m.velocity;
                }
            }
        }
    }

    bool rc_online() const {
        return (now() - rc_valid_stamp_).seconds() < 0.3;
    }

    bool attitude_online() const {
        return (now() - attitude_stamp_).seconds() < feedback_timeout_sec_ &&
               std::isfinite(attitude_.yaw) && std::isfinite(attitude_.pitch) &&
               std::isfinite(attitude_.yaw_vel) && std::isfinite(attitude_.pitch_vel);
    }

    bool use_imu_velocity() const { return velocity_feedback_source_ == "imu"; }

    // 电机反馈新鲜度。⚠️ 不能只看 online 标志：反馈一旦停了，
    // 最后一次写入的 online=true 会永远留着，云台会在没有真实
    // 反馈的情况下继续出力。
    bool motors_online() const {
        return (now() - motor_stamp_).seconds() < feedback_timeout_sec_;
    }

    // 速度反馈刷新：**即使本周期不出力也要刷新**，否则状态话题里会一直
    // 显示掉线前的最后一个（可能很大的）值，现场判断会被误导。
    void refresh_feedback() {
        if (use_imu_velocity()) {
            yaw_vel_fdb_ =
                std::isfinite(attitude_.yaw_vel) ? yaw_imu_sign_ * attitude_.yaw_vel : 0.0;
            pitch_vel_fdb_ = std::isfinite(attitude_.pitch_vel)
                                 ? pitch_imu_sign_ * attitude_.pitch_vel
                                 : 0.0;
        } else {
            yaw_vel_fdb_ = yaw_valid_ ? yaw_vel_motor_ : 0.0;
            pitch_vel_fdb_ = pitch_valid_ ? pitch_vel_motor_ : 0.0;
        }
    }

    static void require_positive(double v, const char* name) {
        if (!std::isfinite(v) || v <= 0.0)
            throw std::invalid_argument(std::string{name} + " 必须是有限正数");
    }

    static bool is_pm_one(double v) {
        return std::isfinite(v) && std::abs(std::abs(v) - 1.0) <= 1e-9;
    }

    static bool is_zero_or_pm_one(double v) {
        return std::isfinite(v) && (is_pm_one(v) || std::abs(v) <= 1e-9);
    }

    // IMU 角符号：**严格 ±1**。
    //   位置环用的是硬编码 +1（current_pitch() = attitude.pitch - zero），
    //   速度环乘 imu_sign。两者必须同号，否则内环相对外环就是正反馈，
    //   所以这里只允许 ±1，且 IMU 模式下必须 +1（见 enforce_sign_convention）。
    static void enforce_unit_sign(double v, const char* name) {
        if (!is_pm_one(v))
            throw std::invalid_argument(std::string{name} + " 只能是 +1 或 -1");
    }

    // 轴输出符号：**允许多一个 0**。
    // ⚠️ 0 的语义是"该轴恒下发 0 力矩"，专用于**台架单轴隔离**：
    //    测 pitch 时把 yaw_output_sign 设 0、测 yaw 时把 pitch_output_sign 设 0
    //    （见 sentry_tuner/pitch_hold_test.py、pitch_step_test.py、
    //      pitch_gravity_id.py、yaw_return_test.py —— 它们会 snapshot 原值
    //      并在 finally 里恢复）。0 是安全的：该轴完全没有闭环，不存在正反馈。
    //    仍然拒绝 0.5 / 2 这类中间值，那只会让闭环增益莫名缩放。
    static void enforce_axis_sign(double v, const char* name) {
        if (!is_zero_or_pm_one(v))
            throw std::invalid_argument(
                std::string{name} + " 只能是 +1 / -1 / 0（0 = 台架单轴隔离）");
    }

    // 见文件头"符号自洽性"一节。用 IMU 角度反馈时闭环增益的符号是
    //     位置反馈(+1) x 速度反馈(imu_sign) x 被控对象(+1，两点标定实测)
    //                                  x 输出(output_sign)
    // 要维持负反馈：imu_sign 必须 +1；output_sign 必须 +1 或 0。
    // output_sign = -1 恰好就是"只翻输出方向"的正反馈组合（f2ebe60 那次
    // "把 pitch 电机反过来"的错误），必须拒绝。
    void enforce_sign_convention() const {
        if (!use_imu_feedback())
            return;   // motor 反馈模式（降级/诊断）不判定被控对象方向
        if (yaw_imu_sign_ != 1.0 || pitch_imu_sign_ != 1.0) {
            throw std::invalid_argument(
                "yaw_imu_sign / pitch_imu_sign 必须为 +1：位置环固定 +1，"
                "速度环乘 imu_sign，单独翻 imu_sign 会让内外环反号（正反馈）。"
                "若要改角度正方向约定，请在自瞄侧乘 -1，不要在云台侧翻"
                "（见 docs/PITCH_SIGN_CALIBRATION.md）");
        }
        if (yaw_output_sign_ < -1e-9 || pitch_output_sign_ < -1e-9) {
            throw std::invalid_argument(
                "yaw_output_sign / pitch_output_sign 不能为 -1：位置反馈与被控"
                "对象实测都是 +1，单独翻输出方向会把负反馈变成正反馈，"
                "表现为上电即满转矩抽搐（f2ebe60 那次事故）。"
                "需要反向时请在自瞄侧处理（见 docs/PITCH_SIGN_CALIBRATION.md）");
        }
        if (std::abs(yaw_output_sign_) <= 1e-9 || std::abs(pitch_output_sign_) <= 1e-9) {
            RCLCPP_WARN(get_logger(),
                        "轴输出隔离生效：yaw_output_sign=%.1f pitch_output_sign=%.1f"
                        "（被隔离轴恒下发 0 力矩）。这是**台架单轴隔离**用法，"
                        "上车前必须恢复 +1！",
                        yaw_output_sign_, pitch_output_sign_);
        }
    }

    void reset_pids() {
        yaw_angle_pid_.reset();
        pitch_angle_pid_.reset();
        yaw_vel_pid_.reset();
        pitch_vel_pid_.reset();
    }

    bool use_imu_feedback() const { return angle_feedback_source_ == "imu"; }

    // 原 C 的 Angle_solution(): 用同一时刻的电机机械角和 IMU 角建立固定偏移。
    // 关键：只能在 INIT 已经用编码器回到机械中值之后锁存，不能在任意上电位置
    // 提前锁存。否则云台不在中值时，INIT 会朝错误方向顶。
    bool latch_imu_zero() {
        if (!use_imu_feedback())
            return true;
        if (imu_zero_valid_)
            return true;
        if (!attitude_online() || !yaw_valid_ || !pitch_valid_)
            return false;
        // ⚠️ pitch 是单圈编码器：wrap_pi(motor - mid) 只在
        //    |真值| < pi 时才等于真实关节偏移。本车机械行程实测 1.28 rad
        //    （上 -0.736 / 下 +0.547），所以给一个宽松但有效的哨兵：
        //    偏出 ±1.5 rad 说明 pitch_mid 配错或编码器不在真值分支上，
        //    此时锁存出来的零位会整体错掉（最多 2pi），必须拒绝而不是硬用。
        const double pitch_rel = wrap_pi(pitch_angle_motor_ - pitch_mid_);
        if (std::abs(pitch_rel) > kPitchEncoderSanityRad) {
            RCLCPP_ERROR(get_logger(),
                         "拒绝锁存零位：pitch 电机单圈角-中值 = %.3f rad 超出"
                         "机械行程哨兵 %.2f rad（检查 pitch_mid / 编码器），"
                         "本周期按无效处理",
                         pitch_rel, kPitchEncoderSanityRad);
            return false;
        }
        yaw_imu_zero_ = wrap_pi(
            static_cast<double>(attitude_.yaw) -
            wrap_pi(yaw_angle_motor_ - yaw_mid_));
        pitch_imu_zero_ =
            static_cast<double>(attitude_.pitch) - pitch_rel;
        imu_zero_valid_ = true;
        RCLCPP_WARN(get_logger(),
                    "INIT 完成，锁存 IMU 机械零位：yaw_zero=%.4f pitch_zero=%.4f",
                    yaw_imu_zero_, pitch_imu_zero_);
        return true;
    }

    bool output_active(uint8_t mode) const {
        if (!enable_output_ || fault_latched_)
            return false;
        if (require_arm_cycle_ && !armed_)
            return false;
        if (mode == sentry_msgs::msg::GimbalState::MODE_ZERO_FORCE ||
            mode == sentry_msgs::msg::GimbalState::MODE_RC_ERR ||
            mode == sentry_msgs::msg::GimbalState::MODE_ERROR)
            return false;
        // ⚠️ 电机反馈必须"新鲜"：反馈停了以后 online 会一直留着 true，
        //    没有这道门云台会拿陈旧反馈继续出力。
        if ((!rc_online() && !bench_no_rc_) || !yaw_valid_ || !pitch_valid_ ||
            !motors_online())
            return false;
        if (use_imu_feedback()) {
            // INIT 阶段允许使用编码器找机械中值；找到后再锁 IMU 零位。
            if (!attitude_online())
                return false;
            if (mode != sentry_msgs::msg::GimbalState::MODE_INIT && !imu_zero_valid_)
                return false;
        }
        if (use_imu_velocity() && !attitude_online())
            return false;
        return true;
    }

    // -------------------------------------------------------------------------
    void control_loop() {
        const auto t = std::chrono::steady_clock::now();
        if (bench_init_at_current_position_ && bench_no_rc_ && enable_output_ &&
            std::chrono::duration<double>(t - camera_output_start_).count() >= camera_output_lease_sec_) {
            const auto result = set_parameters_atomically({rclcpp::Parameter("enable_output", false)});
            if (!result.successful) {
                enable_output_ = false;
                armed_ = false;
                reset_pids();
            }
            RCLCPP_WARN(get_logger(), "Camera output lease expired; outputs disabled");
        }
        double dt = std::chrono::duration<double>(t - last_time_).count();
        last_time_ = t;
        // dt 双向截断：<=0 / NaN（时钟异常）和"一次大卡顿"都不能让
        // 定时器 / PID 一步跨过去。上限 0.1s 覆盖 10Hz 级别的严重卡顿，
        // 又不会让力矩限速率失效（限速率另用 kMaxSlewDt 截断）。
        if (!(dt > 0.0) || dt > 0.1)
            dt = 1.0 / control_rate_;

        // ---- 1. 模式判定（优先级：掉线/解析错误 > 下档安全 > 上/中档）----
        // ET08A：rc.s[0] 是 SC（云台模式），rc.s[1] 是 SB。
        //       SC 下=安全，中=IMU，上=自瞄。不要拿 SB 当云台安全开关。
        uint8_t mode = sentry_msgs::msg::GimbalState::MODE_ZERO_FORCE;
        const bool rc_ok = rc_online() || bench_no_rc_;
        const int sw = (bench_no_rc_ && bench_sw_sc_ >= 0)
                           ? bench_sw_sc_
                           : (bench_no_rc_ ? 3 : (rc_ok ? rc_.s[0] : -1));
        if (!rc_ok) {
            mode = sentry_msgs::msg::GimbalState::MODE_RC_ERR;
            initialized_ = false;
            imu_zero_valid_ = false;
            // 遥控器掉线后重新要求一次完整的下档保持 + 离开下档。
            if (require_arm_cycle_)
                armed_ = false;
            arm_seen_down_ = false;
            arm_hold_elapsed_ = 0.0;
            last_sw_ = -1;
        } else if (sw == 2) {                 // 下档：安全档
            mode = sentry_msgs::msg::GimbalState::MODE_ZERO_FORCE;
            initialized_ = false;
            // 下次 INIT 必须重新用编码器回机械中值，再建立新的 IMU 零位。
            // 保留旧零位会使 INIT 错用上次姿态，甚至直接跳过回中。
            imu_zero_valid_ = false;
            // 每次回到下档都撤销 arm；必须重新“下档保持 -> 离开下档”。
            if (require_arm_cycle_)
                armed_ = false;
            if (last_sw_ != 2)
                arm_hold_elapsed_ = 0.0;
            arm_hold_elapsed_ += dt;
            // 必须连续保持下档 >= arm_hold_sec，之后离开下档才算解锁。
            if (arm_hold_elapsed_ >= arm_hold_sec_) {
                arm_seen_down_ = true;
                fault_latched_ = false;       // 故障只能在下档保持后复位
                // 明确的下档保持手势 -> 允许下一次 INIT 重新尝试回中
                // （否则俯仰被重力压在止点上时，第一次放弃后就不再尝试，
                //  操作手会把"不动"误判成故障）。
                init_gave_up_ = false;
                over_speed_elapsed_ = 0.0;
            }
            last_sw_ = 2;
        } else if (sw != 1 && sw != 3) {      // 遥控器解析异常：绝不猜模式
            mode = sentry_msgs::msg::GimbalState::MODE_ERROR;
            initialized_ = false;
            imu_zero_valid_ = false;
            if (require_arm_cycle_)
                armed_ = false;
            arm_seen_down_ = false;
            arm_hold_elapsed_ = 0.0;
            last_sw_ = -1;
        } else {
            // 只有先在下档保持过、再离开下档，才真正解锁。
            if (arm_seen_down_)
                armed_ = true;
            arm_hold_elapsed_ = 0.0;
            last_sw_ = sw;
            if (!initialized_)
                mode = sentry_msgs::msg::GimbalState::MODE_INIT;
            else if (sw == 1)
                mode = sentry_msgs::msg::GimbalState::MODE_AUTO_AIM;
            else
                mode = sentry_msgs::msg::GimbalState::MODE_IMU;
        }
        // 台架旁路：不依赖遥控器，软件强制 armed；正常模式默认 false。
        if (bench_no_rc_ && enable_output_ && !fault_latched_)
            armed_ = true;
        if (fault_latched_)
            mode = sentry_msgs::msg::GimbalState::MODE_ERROR;

        // 模式切换时清掉上一模式状态；进入 IMU/自瞄时把参考同步到当前姿态，
        // 避免从 INIT/搜索切回闭环时出现角度阶跃。
        if (mode != last_mode_) {
            search_phase_ = 0.0;
            search_hold_elapsed_ = 0.0;
            // 换档后下一次进搜索要重新按"当前位置"居中（见 MODE_AUTO_AIM 分支）
            search_center_set_ = false;
            // ⚠️ 这里必须挡非有限值：切换那一刻 IMU 恰好正常/掉线的边界上
            //    会把 NaN 写进参考角，之后 wrap_pi(NaN)==0 会把它悄悄变成
            //    "转到正前方"，或者让参考角永远粘住。
            search_center_yaw_ = finite_or(current_yaw(), 0.0);
            init_elapsed_ = 0.0;
            last_verdict_ = TargetVerdict::kStale;
            if (mode == sentry_msgs::msg::GimbalState::MODE_IMU ||
                mode == sentry_msgs::msg::GimbalState::MODE_AUTO_AIM) {
                ref_yaw_ = finite_or(current_yaw(), 0.0);
                ref_pitch_ = finite_or(current_pitch(), 0.0);
            }
            last_mode_ = mode;
        }

        // ---- 2. 更新目标角度 ----
        switch (mode) {
        case sentry_msgs::msg::GimbalState::MODE_INIT: {
            // INIT 阶段 current_yaw/pitch 还没锁 IMU 零位，因此自动退回
            // 电机编码器角，把机械中值作为 0 点。到位稳定后才锁 IMU 零位。
            const double cur_yaw = current_yaw();
            const double cur_pitch = current_pitch();

            if (bench_init_at_current_position_ && bench_no_rc_) {
                ref_yaw_ = finite_or(cur_yaw, 0.0);
                ref_pitch_ = finite_or(cur_pitch, 0.0);
                reset_pids();
                if (enable_output_ && armed_) {
                    if (!yaw_valid_ || !pitch_valid_ || !std::isfinite(cur_yaw) ||
                        !std::isfinite(cur_pitch) || cur_yaw < yaw_lower_limit_ ||
                        cur_yaw > yaw_upper_limit_ || cur_pitch < pitch_lower_ ||
                        cur_pitch > pitch_upper_ || std::abs(yaw_vel_fdb_) > 0.1 ||
                        std::abs(pitch_vel_fdb_) > 0.1) {
                        fault_latched_ = true;
                        RCLCPP_ERROR(get_logger(), "Bench pose initialization rejected; outputs stopped");
                    } else {
                        initialized_ = true;
                        init_gave_up_ = false;
                        RCLCPP_INFO(get_logger(), "Bench holding encoder pose; mechanical mids unchanged");
                    }
                }
                break;
            }

            // "放弃回中"的统一出口：就地锁存零位 + 把参考角贴到当前姿态
            // （误差立刻归零，不会再往机械止点上顶）。
            // ⚠️ 不用 fault_latched_ 是因为俯仰被炮管重力压在止点上时
            //    "回到机械中值"物理上做不到（炮管会自己坠回去），把整车
            //    锁死会让哨兵永远起不来；而锁存零位本身在任何位置都成立
            //    （IMU 角和电机角是同一时刻读的，偏移量与位置无关）。
            auto give_up = [&](const char* why) {
                if (!latch_imu_zero()) {
                    // 连零位都建立不起来（IMU / 电机反馈不可用）：
                    // 没有安全工作点，只能锁死输出。
                    fault_latched_ = true;
                    reset_pids();
                    RCLCPP_ERROR(get_logger(),
                                 "云台 INIT 无法建立零位（%s），已锁死输出；"
                                 "回到下档保持 %.2fs 可复位",
                                 why, arm_hold_sec_);
                    return;
                }
                initialized_ = true;
                init_gave_up_ = true;
                ref_yaw_ = cur_yaw;
                ref_pitch_ = cur_pitch;
                reset_pids();
                RCLCPP_ERROR(get_logger(),
                             "云台 INIT 未能在 %.2fs 内回到机械中值（%s），"
                             "已放弃回中并**就地锁存零位** yaw=%.3f pitch=%.3f，"
                             "参考角已贴到当前姿态（不会再顶机械限位）。"
                             "请检查配重/摩擦；若确需回中，请加大 max_gimbal_torque "
                             "或填入 pitch 重力前馈系数后重启",
                             init_timeout_sec_, why, cur_yaw, cur_pitch);
            };

            if (init_gave_up_) {
                // 本上电周期已经放弃过回中：不再重复顶机械止点。
                give_up("本上电周期已放弃回中");
                break;
            }

            ref_yaw_ = 0.0;
            ref_pitch_ = 0.0;
            const double dy = wrap_pi(ref_yaw_ - cur_yaw);
            const double dp = wrap_pi(ref_pitch_ - cur_pitch);
            if (std::abs(dy) < 0.02 && std::abs(dp) < 0.02 &&
                std::abs(yaw_vel_fdb_) < 0.05 && std::abs(pitch_vel_fdb_) < 0.05) {
                if (latch_imu_zero()) {
                    initialized_ = true;
                    init_gave_up_ = false;
                    reset_pids();
                    RCLCPP_INFO(get_logger(), "INIT 到位，已锁存 IMU 机械零位");
                }
            } else if (enable_output_ && armed_ && !fault_latched_) {
                // ⚠️ 计时只在"确实在尝试回中"（已使能 + 已解锁）时累积，
                //    而且**不允许被瞬时反馈抖动清零**：旧实现在
                //    !output_active 分支里把 init_elapsed_ 归零，IMU 抖一下
                //    计时就从头再来，云台可以无限期顶着机械止点。
                init_elapsed_ += dt;
                if (init_elapsed_ > init_timeout_sec_)
                    give_up("超时");
            }
            break;
        }
        case sentry_msgs::msg::GimbalState::MODE_IMU: {
            // 遥控器 + 鼠标控制（增量式）；对应原 C
            //   gimbal_yaw_pitch_direct.c:396-397
            //   reference.pitch -= fp32_deadline(rc.ch[1], -20, 20)/SENSITIVITY
            // ⚠️ 两处必须与原实现一致：
            //   1) 摇杆先过 ±rc_deadband 死区 —— 旧移植把这个参数声明了却
            //      从未使用，中位抖动会让云台持续缓慢漂移；
            //   2) 原车是 1ms 周期，这里按实测 dt 归一化到 1ms，
            //      改控制频率（500/1000/2000Hz）不会改变操控手感。
            const double tick = dt / kCboardTickSec;
            const double dy =
                (rc_deadband_apply(rc_.ch[0], rc_deadband_) / rc_sensitivity_ +
                 rc_.mouse_x / mouse_sensitivity_) * tick;
            const double dp =
                (rc_deadband_apply(rc_.ch[1], rc_deadband_) / rc_sensitivity_ +
                 rc_.mouse_y / mouse_sensitivity_) * tick;
            // 摇杆满幅的积分速度高于角度环速度上限；不限制领先量时，
            // 持续推杆会积累很远的参考角，松杆后云台仍追旧指令。
            const double imu_yaw_now = finite_or(current_yaw(), 0.0);
            const double yaw_next = wrap_pi(finite_or(ref_yaw_, imu_yaw_now) - dy);
            const double yaw_lead = wrap_pi(yaw_next - imu_yaw_now);
            ref_yaw_ = wrap_pi(imu_yaw_now + std::clamp(
                yaw_lead, -rc_reference_max_lead_rad_, rc_reference_max_lead_rad_));
            // ⚠️ 限位是"相对启动零位"的数值范围。若云台当前已经落在限位
            //    之外（上电被重力压在止点上、或 INIT 放弃回中），直接把 ref
            //    夹回限位会产生一个回夹阶跃；所以把限位临时扩到包含当前角。
            const double imu_pitch_now = current_pitch();
            const double p_lo = std::min(pitch_lower_, imu_pitch_now);
            const double p_hi = std::max(pitch_upper_, imu_pitch_now);
            const double pitch_next = std::clamp(
                finite_or(ref_pitch_, imu_pitch_now) - dp, p_lo, p_hi);
            ref_pitch_ = std::clamp(pitch_next,
                                    imu_pitch_now - rc_reference_max_lead_rad_,
                                    imu_pitch_now + rc_reference_max_lead_rad_);
            aim_mode_ = sentry_msgs::msg::GimbalState::AIM_SEARCHING;
            last_verdict_ = TargetVerdict::kStale;   // 下次进自瞄重新判定
            break;
        }
        case sentry_msgs::msg::GimbalState::MODE_AUTO_AIM: {
            // 上游崩溃 / 丢目标 / 脏数据都不能继续顶旧目标 —— 用安全门判一次。
            const double age = (now() - command_stamp_).seconds();
            const TargetVerdict verdict = gate_.check(
                command_.gimbal_yaw, command_.gimbal_pitch, command_.tracking,
                command_.gimbal_valid, age);

            if (verdict == TargetVerdict::kOk) {
                // 从搜索/丢目标重回跟踪：丢掉旧积分，避免重捕获瞬间被旧 P 项推飞。
                if (last_verdict_ != TargetVerdict::kOk) {
                    reset_pids();
                    // 新捕获：先按 aim_reacq_slew_rad_s 慢速逼近，别全速甩过去
                    reacq_approach_ = true;
                    reacq_approach_elapsed_ = 0.0;
                }
                // ⚠️ 关键修复：**不能**把 ref_yaw_ 直接赋成目标角。
                //    赋值等于给角度环一个阶跃 -> 角度环输出瞬间顶到
                //    max_out(13 rad/s) -> 角速度环随即满电流 30000。
                //    实车"大幅度甩云台、完全丢掉目标"就是这么来的
                //    （原 C 板 gimbal_yaw_pitch_direct.c:380 直接把上位机角度当 setpoint）。
                //    这里改成按 aim_max_slew_rad_s 爬过去。
                target_yaw_ = static_cast<double>(command_.gimbal_yaw);
                // 目标始终落在配置的机械软限位内。参考角在下面按速率爬回，
                // 所以上电在限位外也不会发生参考角阶跃。不能把实际角度作为
                // 新上限：一次超调会抬高下一拍的限位，反复追踪时不断向外漂移。
                target_pitch_ =
                    std::clamp(static_cast<double>(command_.gimbal_pitch),
                               pitch_lower_, pitch_upper_);
                // 慢速逼近：参考角用更小的限速爬向目标（到位/超时后恢复 aim_max_slew）
                const double slew =
                    reacq_approach_ ? aim_reacq_slew_rad_s_
                                   : gate_.params().max_slew_rad_s;
                ref_yaw_ = gate_.slew_toward_rate(ref_yaw_, target_yaw_, dt, slew);
                ref_pitch_ = gate_.slew_pitch_toward(ref_pitch_, target_pitch_, dt);
                if (reacq_approach_) {
                    reacq_approach_elapsed_ += dt;
                    const double gap = std::abs(wrap_pi(target_yaw_ - ref_yaw_));
                    if (gap < 0.15 || reacq_approach_elapsed_ > 2.0)
                        reacq_approach_ = false;
                }
                aim_mode_ = sentry_msgs::msg::GimbalState::AIM_TRACKING;
                // 下次丢目标要重新以"丢的那一刻所在位置"为中心
                search_center_set_ = false;
            } else {
                // 丢目标 / 上游超时 / tracking=false / NaN / 越界。
                // 关键：先原地保持 search_hold_sec，再以"丢目标时所在位置"为中心扫掠。
                // 旧版直接以绝对 0 为中心扫，目标丢失瞬间会把云台拉回正前方，
                // 表现就是大幅甩一下、彻底丢失目标。
                // ⚠️ 除了「锁着锁着丢了」，还有一条路径会进搜索：
                //    上电后一直没锁到目标（进入 AUTO_AIM 后第一帧就不是 kOk）。
                //    那时 search_center_yaw_ 还停在初值 0.0 = 正前方；如果云台
                //    此刻在 ±pi 附近，第一次扫掠会先甩接近 pi 的回中动作。
                //    用 search_center_set_ 保证「每次真正进搜索只居中一次」，
                //    而且一定是按「当前所在位置」居中。
                if (last_verdict_ == TargetVerdict::kOk || !search_center_set_) {
                    // 丢失目标瞬间先清两个环，否则旧积分会继续推动云台。
                    reset_pids();
                    search_phase_ = 0.0;
                    search_hold_elapsed_ = 0.0;
                    // 以"丢目标那一刻所在位置"为中心扫掠；IMU 恰好非有限时
                    // 退回上一个参考角，绝不把它折成 0（= 正前方）。
                    search_center_yaw_ = finite_or(current_yaw(), ref_yaw_);
                    search_center_set_ = true;
                    // 只在进入丢靶保持时锁存一次位置。每拍跟随当前角会让
                    // 位置误差始终为零，pitch 失去制动后靠惯性/重力继续点头。
                    ref_yaw_ = finite_or(current_yaw(), ref_yaw_);
                    ref_pitch_ = finite_or(current_pitch(), ref_pitch_);
                }
                aim_mode_ = sentry_msgs::msg::GimbalState::AIM_SEARCHING;
                if (search_hold_elapsed_ < search_hold_sec_) {
                    search_hold_elapsed_ += dt;
                    // 固定丢靶瞬间的位置，让外环主动刹住惯性。
                } else {
                    // ⚠️ 2026-09-22：搜索从"丢失点附近 ±search_range 正弦摆"改成
                    //    **匀速 360° 连续自转**。原因：正弦摆只在丢失点附近 ±26°
                    //    来回扫，背后/侧面的目标永远扫不到（哨兵丢靶后必须能扫一圈）。
                    //    search_velocity_ 现在是自转角速度 [rad/s]（0.3 -> 21s 一圈）。
                    //    ref_yaw_ 用 wrap_pi 累加，角度本身仍然落在 [-pi,pi]，
                    //    但每拍都是"继续往同一方向转"，所以是连续自转而不是绕远路。
                    (void)search_center_yaw_;
                    (void)search_range_;
                    ref_yaw_ = wrap_pi(ref_yaw_ + search_spin_sign_ * search_velocity_ * dt);
                    ref_pitch_ = gate_.slew_pitch_toward(ref_pitch_, 0.0, dt);
                }
                warn_verdict(verdict);
            }
            last_verdict_ = verdict;
            break;
        }
        default:
            break;
        }

        // ---- 3. 双环 ----
        double yaw_current = 0.0, pitch_current = 0.0;

        // ⚠️ 这里是本周期第一次调用 output_active()；第 4 步下发之前还会再
        //    调用一次 —— 那不是冗余：如果本周期内速度超限刚把
        //    fault_latched_ 置起来，第二次调用必须**立刻**反映出来
        //    （发 NaN，而不是这一拍算出来的转矩）。
        const bool output_on = output_active(mode);
        const bool resumed = output_on && !prev_output_on_;
        // 注入看门狗每周期都跑：不出力期间也要让陈旧注入自动失效。
        tuner_.check_watchdog();
        if (!output_on) {
            // 无力 / 掉线 / 未使能 / 未解锁 / 故障：清 PID，绝不保留旧积分
            reset_pids();
            // ⚠️ 这里**不能**清 init_elapsed_。旧实现清了，于是 INIT 期间
            //    IMU 抖一下计时就归零，云台可以无限期顶着机械限位；
            //    它只在离开 INIT / 回到下档时清零。
            search_phase_ = 0.0;
            last_verdict_ = TargetVerdict::kStale;
            over_speed_elapsed_ = 0.0;
            // 无力期间把"上一周期力矩"清零，下次使能也从 0 平滑上升
            yaw_out_prev_ = 0.0;
            pitch_out_prev_ = 0.0;
            pitch_ff_ = 0.0;
            refresh_feedback();   // 状态话题里不能是掉线前的陈旧速度
        } else if (yaw_valid_ && pitch_valid_) {
            if (resumed && mode != sentry_msgs::msg::GimbalState::MODE_INIT) {
                // 无力 -> 使能 的跳变（遥控器掉线恢复 / 重新解锁 / 故障复位）：
                // 这段期间云台可能已经被重力带走了很远，沿用一个陈旧参考角
                // 会产生一个大角度误差 -> 大角速度 -> 大转矩（"恢复那一下
                // 猛甩"）。把参考贴回当前姿态，误差归零，之后由摇杆/自瞄正常驱动。
                // 注意 INIT 例外：INIT 的任务就是主动走到机械中值。
                ref_yaw_ = finite_or(current_yaw(), 0.0);
                ref_pitch_ = finite_or(current_pitch(), 0.0);
                reset_pids();
                yaw_out_prev_ = 0.0;
                pitch_out_prev_ = 0.0;
                RCLCPP_WARN(get_logger(),
                            "输出使能：参考角已重新贴到当前姿态 "
                            "(yaw=%.3f pitch=%.3f)",
                            ref_yaw_, ref_pitch_);
            }
            refresh_feedback();

            if (yaw_travel_limit_enabled_ &&
                (current_yaw() < yaw_lower_limit_ || current_yaw() > yaw_upper_limit_ ||
                 (bench_init_at_current_position_ &&
                  (current_pitch() < pitch_lower_ || current_pitch() > pitch_upper_)))) {
                fault_latched_ = true;
                reset_pids();
                yaw_out_prev_ = pitch_out_prev_ = 0.0;
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                    "Outside travel limits: yaw %.4f [%.4f, %.4f], pitch %.4f [%.4f, %.4f]; outputs stopped",
                    current_yaw(), yaw_lower_limit_, yaw_upper_limit_,
                    current_pitch(), pitch_lower_, pitch_upper_);
            }

            // 软件超速保护：正反馈 / 符号接反时锁死输出，直到回到下档。
            // ⚠️ 必须**持续超限** kOverSpeedHoldSec 才锁存：单帧 CAN 抖动或
            //    一帧脏数据就让整车瘫到下次下档动作，是不可接受的
            //    （台架上见过瞬时尖峰）。锁存前的这段窗口里力矩仍受
            //    max_torque_slew_nm_s 限制，不会因为多等 50ms 就失控。
            const double yaw_safety_vel = use_imu_velocity() ? yaw_vel_fdb_ : yaw_vel_motor_raw_;
            const double pitch_safety_vel = use_imu_velocity() ? pitch_vel_fdb_ : pitch_vel_motor_raw_;
            if (std::abs(yaw_safety_vel) > max_abs_feedback_vel_ ||
                std::abs(pitch_safety_vel) > max_abs_feedback_vel_) {
                over_speed_elapsed_ += dt;
                if (over_speed_elapsed_ >= kOverSpeedHoldSec) {
                    fault_latched_ = true;
                    reset_pids();
                    yaw_out_prev_ = 0.0;   // 下一拍从 0 起，不保留旧力矩
                    pitch_out_prev_ = 0.0;
                    RCLCPP_ERROR(get_logger(),
                                 "云台反馈速度持续超限 %.3fs，已锁死输出 "
                                 "(yaw=%.2f pitch=%.2f rad/s > %.2f)；"
                                 "回到下档保持 %.2fs 可复位",
                                 over_speed_elapsed_, yaw_safety_vel, pitch_safety_vel,
                                 max_abs_feedback_vel_, arm_hold_sec_);
                } else {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 200,
                                         "云台反馈速度超限 (yaw=%.2f pitch=%.2f > %.2f)"
                                         " 已持续 %.3fs，达到 %.3fs 即锁存输出",
                                         yaw_safety_vel, pitch_safety_vel,
                                         max_abs_feedback_vel_, over_speed_elapsed_,
                                         kOverSpeedHoldSec);
                }
            } else {
                over_speed_elapsed_ = 0.0;
            }

            // 角度环（可被 tuner 直接覆盖目标角）
            // ⚠️ 注入值也必须限速：直接阶跃会让角度环瞬间要求一个大角速度，
            //    在重力/静摩擦大的 pitch 轴上就是卡顿 + 砸回。
            const double inj_yaw = tuner_.value("gimbal_yaw_angle", ref_yaw_);
            const double inj_pitch = tuner_.value("gimbal_pitch_angle", ref_pitch_);
            ref_yaw_ = gate_.slew_toward(ref_yaw_, inj_yaw, dt);
            ref_pitch_ = gate_.slew_pitch_toward(ref_pitch_, inj_pitch, dt);

            if (yaw_travel_limit_enabled_)
                ref_yaw_ = std::clamp(ref_yaw_, yaw_lower_limit_, yaw_upper_limit_);
            if (bench_init_at_current_position_)
                ref_pitch_ = std::clamp(ref_pitch_, pitch_lower_, pitch_upper_);

            const double yaw_err = wrap_pi(ref_yaw_ - current_yaw());
            const double pitch_err = ref_pitch_ - current_pitch();

            // 参考角速度前馈：见 aim_ff_vel_gain 的说明。
            // 用"窗口一阶差分"而不是逐拍差分 —— /sentry/command 每 ~41ms 才更新一次
            // （相机 24fps），逐拍差分是"0 与巨大尖峰"交替，没法当前馈用。
            double yaw_ff = 0.0;
            if (aim_ff_deriv_gain_ != 0.0) {
                const double t_now = now().seconds();
                if (!(ref_yaw_ff_prev_t_ > 0.0) || !std::isfinite(ref_yaw_ff_prev_t_)) {
                    ref_yaw_ff_prev_ = ref_yaw_;
                    ref_yaw_ff_prev_t_ = t_now;
                    ref_yaw_ff_rate_ = 0.0;
                } else if (t_now - ref_yaw_ff_prev_t_ >= aim_ff_window_sec_) {
                    const double span = t_now - ref_yaw_ff_prev_t_;
                    ref_yaw_ff_rate_raw_ = wrap_pi(ref_yaw_ - ref_yaw_ff_prev_) / span;
                    ref_yaw_ff_prev_ = ref_yaw_;
                    ref_yaw_ff_prev_t_ = t_now;
                }
                // 每拍一阶低通：把 24fps 的方波速率磨成平滑速率
                {
                    const double tau = aim_ff_filter_sec_;
                    const double alpha = (tau > 0.0 && std::isfinite(tau))
                                             ? dt / (tau + dt)
                                             : 1.0;
                    ref_yaw_ff_rate_ += alpha * (ref_yaw_ff_rate_raw_ - ref_yaw_ff_rate_);
                }
                yaw_ff = aim_ff_deriv_gain_ * ref_yaw_ff_rate_;
                if (aim_ff_vel_limit_ > 0.0)
                    yaw_ff = std::clamp(yaw_ff, -aim_ff_vel_limit_, aim_ff_vel_limit_);
                if (!std::isfinite(yaw_ff))
                    yaw_ff = 0.0;
            }

            // ⚠️ 前馈是**叠加**在角度环输出上的：不夹的话总速度指令会变成
            //    max_out + FF，等于把 yaw_angle_max_out 这道速度刀偷偷抬高。
            //    这里把"角度环输出 + 前馈"的整体再夹回 max_out。
            // ---- 上游 ff_v 前馈（"锁得死"的正解）----
            // /sentry/aim_ff 给的是云台控制坐标系下的目标角速度 [rad/s]，
            // 直接加到速度环目标上：误差项就只负责修残差，不再需要"先落后一点"。
            // 上游 ff_v 本身来自 EKF（低噪），所以不像本地数值微分那样放大视觉抖动。
            double ff_yaw_up = 0.0, ff_pitch_up = 0.0;
            if (aim_ff_vel_gain_ != 0.0 && ff_valid_
                && (now() - ff_stamp_).seconds() <= aim_ff_timeout_sec_) {
                ff_yaw_up = aim_ff_vel_gain_ * ff_yaw_vel_;
                ff_pitch_up = aim_ff_vel_gain_ * ff_pitch_vel_;
                const double lim = aim_ff_vel_limit_;
                if (lim > 0.0) {
                    ff_yaw_up = std::clamp(ff_yaw_up, -lim, lim);
                    ff_pitch_up = std::clamp(ff_pitch_up, -lim, lim);
                }
                if (!std::isfinite(ff_yaw_up)) ff_yaw_up = 0.0;
                if (!std::isfinite(ff_pitch_up)) ff_pitch_up = 0.0;
            }

            // 手动档单独使用 yaw 速度上限；自瞄档使用 yaw_angle 的配置值。
            // set_gains 只更新增益，不清 PID 状态，热更新参数也能在下一拍生效。
            auto yaw_angle_gains = g_.at("yaw_angle");
            const double yaw_vel_cap =
                mode == sentry_msgs::msg::GimbalState::MODE_IMU
                    ? rc_yaw_angle_max_out_ : yaw_angle_gains.max_out;
            yaw_angle_gains.max_out = yaw_vel_cap;
            yaw_angle_pid_.set_gains(yaw_angle_gains);
            double yaw_vel_ref = std::clamp(
                yaw_angle_pid_.calc_error(yaw_err, dt) + yaw_ff + ff_yaw_up,
                -yaw_vel_cap, yaw_vel_cap);
            double pitch_vel_ref = pitch_angle_pid_.calc_error(pitch_err, dt) + ff_pitch_up;
            tuner_.publish("gimbal_yaw_angle", ref_yaw_, current_yaw(), yaw_vel_ref);
            tuner_.publish("gimbal_pitch_angle", ref_pitch_, current_pitch(), pitch_vel_ref);

            // 角速度环（可被 tuner 直接覆盖目标角速度）
            yaw_vel_ref = tuner_.value("gimbal_yaw_vel", yaw_vel_ref);
            pitch_vel_ref = tuner_.value("gimbal_pitch_vel", pitch_vel_ref);
            if (yaw_travel_limit_enabled_) {
                yaw_vel_ref = std::clamp(yaw_vel_ref, -yaw_vel_cap, yaw_vel_cap);
                const double pitch_vel_cap = g_.at("pitch_angle").max_out;
                pitch_vel_ref = std::clamp(pitch_vel_ref, -pitch_vel_cap, pitch_vel_cap);
            }
            if (bench_init_at_current_position_ && yaw_travel_limit_enabled_) {
                yaw_vel_ref = sentry_control::travel_velocity(current_yaw(), yaw_vel_ref, yaw_lower_limit_, yaw_upper_limit_);
                pitch_vel_ref = sentry_control::travel_velocity(current_pitch(), pitch_vel_ref, pitch_lower_, pitch_upper_);
            }

            if (!fault_latched_) {
                yaw_current = yaw_vel_pid_.calc(yaw_vel_ref, yaw_vel_fdb_, dt);
                pitch_current = pitch_vel_pid_.calc(pitch_vel_ref, pitch_vel_fdb_, dt);

                // 重力前馈：炮管下重，单靠 P 硬顶必然在静摩擦/机械止点附近卡顿。
                // 系数由慢速开环斜坡辨识（cos 项模拟力臂，sin 项修偏心）。
                const double th = current_pitch();
                pitch_ff_ = (std::isfinite(th) ? pitch_gravity_ff_cos_ * std::cos(th) +
                                                     pitch_gravity_ff_sin_ * std::sin(th)
                                               : 0.0);
                if (!std::isfinite(pitch_ff_))
                    pitch_ff_ = 0.0;

                // ⚠️ 顺序很关键：**先按 max_gimbal_torque 夹一次，再做限速率**。
                //    *_out_prev_ 必须始终等于"真正下发过的那个力矩"，否则把
                //    max_gimbal_torque 从小改大时，限速率会以一个从未下发过的
                //    大值为起点，直接跳变出去（限速率形同虚设）。
                const double cap = max_gimbal_torque_;
                yaw_current = std::clamp(yaw_current, -cap, cap);
                pitch_current = std::clamp(pitch_current + pitch_ff_, -cap, cap);

                // 力矩变化率限制：任何激励（阶跃 / 丢目标 / 符号接反）都不会变成
                // 一次性大力矩冲击。dt 用实测控制周期，但用 kMaxSlewDt 截断 ——
                // 一次调度卡顿不能授权"直接跳满转矩"。
                // yaw 静摩擦补偿（只在该轴"卡住"时加，脱开后由速度环接管）
                if (yaw_stiction_nm_ > 0.0) {
                    const double yerr = wrap_pi(ref_yaw_ - current_yaw());
                    if (std::abs(yerr) > 0.01 && std::abs(yaw_vel_fdb_) < 0.1)
                        yaw_current += yaw_stiction_nm_ * (yerr > 0.0 ? 1.0 : -1.0);
                }

                const double slew_dt = std::min(dt, kMaxSlewDt);
                const double max_d_pitch = max_torque_slew_ * slew_dt;
                const double max_d_yaw = yaw_max_torque_slew_ * slew_dt;
                yaw_current = slew_limited(yaw_current, yaw_out_prev_, max_d_yaw);
                pitch_current = slew_limited(pitch_current, pitch_out_prev_, max_d_pitch);
                yaw_out_prev_ = yaw_current;
                pitch_out_prev_ = pitch_current;
            }
            tuner_.publish("gimbal_yaw_vel", yaw_vel_ref, yaw_vel_fdb_, yaw_current);
            tuner_.publish("gimbal_pitch_vel", pitch_vel_ref, pitch_vel_fdb_, pitch_current);
        }

        // ---- 4. 下发 ----
        sentry_msgs::msg::MotorCommandArray out;
        out.header.stamp = now();
        const double nan = std::numeric_limits<double>::quiet_NaN();
        // 第二次调用（见上面注释）：本周期内可能刚被超速保护锁存。
        const bool active = output_active(mode);
        prev_output_on_ = active;
        auto add = [&](int64_t id, double torque, bool valid) {
            sentry_msgs::msg::MotorCommand c;
            c.can_bus = static_cast<uint8_t>(can_bus_);
            c.motor_type = sentry_msgs::msg::DjiMotorState::TYPE_M6020;
            c.motor_id = static_cast<uint8_t>(id);
            // 反馈无效 / 无力模式 → NaN → bridge 输出 0
            const bool output_ok = valid && active &&
                std::isfinite(torque) && std::isfinite(max_gimbal_torque_) &&
                max_gimbal_torque_ > 0.0;
            c.control_torque = output_ok
                ? std::clamp(torque, -max_gimbal_torque_, max_gimbal_torque_)
                : nan;
            out.commands.push_back(c);
        };
        add(yaw_id_, yaw_output_sign_ * yaw_current, yaw_valid_);
        add(pitch_id_, pitch_output_sign_ * pitch_current, pitch_valid_);
        cmd_pub_->publish(out);

        // ---- 5. 状态 ----
        sentry_msgs::msg::GimbalState st;
        st.header.stamp = now();
        st.yaw = static_cast<float>(current_yaw());
        st.pitch = static_cast<float>(current_pitch());
        st.yaw_velocity = static_cast<float>(yaw_vel_fdb_);
        st.pitch_velocity = static_cast<float>(pitch_vel_fdb_);
        st.ref_yaw = static_cast<float>(ref_yaw_);
        st.ref_pitch = static_cast<float>(ref_pitch_);
        st.aim_mode = aim_mode_;
        st.mode = mode;
        st.initialized = initialized_;
        st.output_enabled = enable_output_;
        st.output_armed = armed_;
        st.output_active = active;
        // 云台-底盘**关节角**（纯编码器量）：底盘跟随/速度旋转必须用这个，
        // 不能用上面的 st.yaw —— 那是 IMU 世界相对角，云台惯性稳定后底盘
        // 转动不会改变它，拿它做跟随误差永不收敛，底盘会持续自转。
        st.joint_yaw = static_cast<float>(wrap_pi(yaw_angle_motor_ - yaw_mid_));
        st.joint_pitch = static_cast<float>(wrap_pi(pitch_angle_motor_ - pitch_mid_));
        state_pub_accum_ += dt;
        if (state_publish_rate_ <= 0.0 || state_pub_accum_ >= 1.0 / state_publish_rate_) {
            state_pub_accum_ = 0.0;
            state_pub_->publish(st);
        }

        if (debug_feedback_) {
            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 1000,
                "[fb] motor yaw=%.3f pitch=%.3f | motor w=%.3f/%.3f | "
                "imu yaw=%.3f pitch=%.3f | imu w=%.3f/%.3f | "
                "ctl yaw=%.3f pitch=%.3f ff=%.3f | "
                "rc s0(SC)=%d s1(SB)=%d | active=%d armed=%d fault=%d "
                "give_up=%d over=%.3f",
                yaw_angle_motor_, pitch_angle_motor_, yaw_vel_motor_, pitch_vel_motor_,
                attitude_.yaw, attitude_.pitch, attitude_.yaw_vel, attitude_.pitch_vel,
                yaw_out_prev_, pitch_out_prev_, pitch_ff_,
                rc_.s[0], rc_.s[1], active ? 1 : 0, armed_ ? 1 : 0, fault_latched_ ? 1 : 0,
                init_gave_up_ ? 1 : 0, over_speed_elapsed_);
        }
    }

    // ---- 参数热更新 ----
    void bind_gain(const std::string& name, const std::string& grp, double* field) {
        params_.on(name, [this, grp, field, name](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v < 0.0)
                throw std::invalid_argument("PID 参数必须是有限非负数");
            if (name.find("_max_out") != std::string::npos && v <= 0.0)
                throw std::invalid_argument("max_out 必须为正数（不能表示无限输出）");
            *field = v;
            apply_gains(grp);
            reset_pids();
        });
    }

    void apply_gains(const std::string& grp) {
        const auto& g = g_.at(grp);
        if (grp == "yaw_angle")
            yaw_angle_pid_.set_gains(g);
        else if (grp == "yaw_velocity")
            yaw_vel_pid_.set_gains(g);
        else if (grp == "pitch_angle")
            pitch_angle_pid_.set_gains(g);
        else if (grp == "pitch_velocity")
            pitch_vel_pid_.set_gains(g);
        RCLCPP_INFO(get_logger(), "[tuner] %s 增益 kp=%.4f ki=%.4f kd=%.4f",
                    grp.c_str(), g.kp, g.ki, g.kd);
    }

    void apply_all_gains() {
        yaw_angle_pid_.set_gains(g_.at("yaw_angle"));
        yaw_vel_pid_.set_gains(g_.at("yaw_velocity"));
        pitch_angle_pid_.set_gains(g_.at("pitch_angle"));
        pitch_vel_pid_.set_gains(g_.at("pitch_velocity"));
    }

    // 反馈角：
    //   imu 模式：IMU 角 - 启动时建立的机械零位（原 C Angle_solution 语义）
    //   motor 模式：GM6020 单圈角 - 机械中值（仅用于验证/降级，不和 IMU 混用）
    [[nodiscard]] double current_yaw() const {
        if (use_imu_feedback() && imu_zero_valid_)
            return wrap_pi(static_cast<double>(attitude_.yaw) - yaw_imu_zero_);
        return wrap_pi(yaw_angle_motor_ - yaw_mid_);
    }
    [[nodiscard]] double current_pitch() const {
        if (use_imu_feedback() && imu_zero_valid_)
            return static_cast<double>(attitude_.pitch) - pitch_imu_zero_;
        // GM6020 编码器是单圈角；机械中值 2.732 靠近 +pi，
        // 跨越 ±pi 时必须取最短角差，不能直接相减得到 -2pi 量级误差。
        return wrap_pi(pitch_angle_motor_ - pitch_mid_);
    }

    // 自瞄目标不可用时提示一次（1s 节流），方便现场定位到底是哪一类问题。
    void warn_verdict(TargetVerdict v) {
        if (v == TargetVerdict::kOk)
            return;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                             "自瞄目标不可用 (%s) -> 进入搜索扫描",
                             sentry_control::to_string(v));
    }

    // ---- 参数 ----
    int64_t can_bus_ = 2, yaw_id_ = 1, pitch_id_ = 2;
    bool yaw_travel_limit_enabled_ = false;
    double yaw_lower_limit_ = -0.7853981633974483;
    double yaw_upper_limit_ = 0.7853981633974483;
    double control_rate_ = 500.0;
    double state_publish_rate_ = 250.0;
    double state_pub_accum_ = 0.0;
    double yaw_mid_ = -0.5, pitch_mid_ = 2.732;
    double pitch_upper_ = 0.24, pitch_lower_ = -0.66;
    double rc_deadband_ = 20.0, mouse_sensitivity_ = 200000.0, rc_sensitivity_ = 100000.0;
    double rc_reference_max_lead_rad_ = 0.12;
    double rc_yaw_angle_max_out_ = 2.2;
    double search_velocity_ = 0.8, search_range_ = 1.2, search_hold_sec_ = 0.8;
    double max_gimbal_torque_ = 0.2223;
    double command_timeout_sec_ = 0.3;
    bool enable_output_ = false;
    bool require_arm_cycle_ = true;
    bool bench_no_rc_ = false;
    bool bench_init_at_current_position_ = false;
    double camera_output_lease_sec_ = 600.0;
    std::chrono::steady_clock::time_point camera_output_start_ = std::chrono::steady_clock::now();
    int64_t bench_sw_sc_ = -1;   // 台架模拟 SC 档位（-1=不用；仅 bench_no_rc 时生效）
    bool armed_ = false;
    bool fault_latched_ = false;
    bool debug_feedback_ = true;
    double feedback_timeout_sec_ = 0.10;
    double max_abs_feedback_vel_ = 20.0;
    double max_torque_slew_ = 4.0;          // N·m/s，pitch 输出力矩变化率限制（缓慢起步防卡顿）
    double yaw_max_torque_slew_ = 20.0;     // N·m/s，yaw 力矩变化率限制（几乎无摩擦，要快速刹车）
    double yaw_stiction_nm_ = 0.0;          // N·m，yaw 静摩擦补偿（0=关闭）
    double pitch_gravity_ff_cos_ = 0.0;     // N·m，乘 cos(控制坐标 pitch)
    double pitch_gravity_ff_sin_ = 0.0;     // N·m，乘 sin(控制坐标 pitch)
    double yaw_out_prev_ = 0.0;             // 上一周期实际下发力矩（控制器坐标）
    double pitch_out_prev_ = 0.0;
    double pitch_ff_ = 0.0;
    double init_timeout_sec_ = 1.5;
    double arm_hold_sec_ = 0.25;
    bool arm_seen_down_ = false;
    int last_sw_ = -1;
    double arm_hold_elapsed_ = 0.0;
    double init_elapsed_ = 0.0;
    bool init_gave_up_ = false;          // 本上电周期内 INIT 已放弃回中
    bool prev_output_on_ = false;        // 上一周期是否真的在下发力矩
    double over_speed_elapsed_ = 0.0;    // 反馈速度已持续超限的时间 [s]
    std::string angle_feedback_source_ = "imu";
    std::string velocity_feedback_source_ = "imu";
    double yaw_imu_sign_ = 1.0, pitch_imu_sign_ = 1.0;
    double yaw_output_sign_ = 1.0, pitch_output_sign_ = 1.0;
    rclcpp::Time command_stamp_{0, 0, RCL_ROS_TIME};

    // ---- 状态 ----
    double yaw_angle_motor_ = 0.0, pitch_angle_motor_ = 0.0;
    double yaw_vel_motor_ = 0.0, pitch_vel_motor_ = 0.0;
    double yaw_vel_motor_raw_ = 0.0, pitch_vel_motor_raw_ = 0.0;
    double motor_velocity_filter_sec_ = 0.0;
    sentry_control::VelocityFilter yaw_velocity_filter_, pitch_velocity_filter_;
    double yaw_vel_fdb_ = 0.0, pitch_vel_fdb_ = 0.0;
    bool yaw_valid_ = false, pitch_valid_ = false;
    bool initialized_ = false;
    bool imu_zero_valid_ = false;
    double yaw_imu_zero_ = 0.0, pitch_imu_zero_ = 0.0;
    double ref_yaw_ = 0.0, ref_pitch_ = 0.0;
    // 上游给的原始目标（未限速），ref_yaw_ 是限速后的实际参考
    double target_yaw_ = 0.0, target_pitch_ = 0.0;
    double search_phase_ = 0.0;
    double search_hold_elapsed_ = 0.0;
    double aim_reacq_slew_rad_s_ = 1.0;
    bool reacq_approach_ = false;
    double reacq_approach_elapsed_ = 0.0;
    double aim_ff_vel_gain_ = 0.0;
    double aim_ff_deriv_gain_ = 0.0;
    double aim_ff_timeout_sec_ = 0.20;
    double ff_yaw_vel_ = 0.0;       // /sentry/aim_ff[0]  [rad/s]
    double ff_pitch_vel_ = 0.0;     // /sentry/aim_ff[1]  [rad/s]
    rclcpp::Time ff_stamp_{0, 0, RCL_ROS_TIME};
    bool ff_valid_ = false;
    double aim_ff_vel_limit_ = 2.0;
    double aim_ff_window_sec_ = 0.02;
    double ref_yaw_ff_prev_ = 0.0;      // 上一次采样点的参考角
    double ref_yaw_ff_prev_t_ = 0.0;    // 上一次采样点的时间 [s]
    double ref_yaw_ff_rate_ = 0.0;      // 参考角速度（低通后，真正用的）
    double ref_yaw_ff_rate_raw_ = 0.0;  // 窗口差分原始值
    double aim_ff_filter_sec_ = 0.10;
    double search_spin_sign_ = 1.0;
    double search_center_yaw_ = 0.0;
    // search_center_yaw_ 是否已按"当前所在位置"设置过（每次进搜索只居中一次）
    bool search_center_set_ = false;
    uint8_t aim_mode_ = sentry_msgs::msg::GimbalState::AIM_SEARCHING;
    uint8_t last_mode_ = sentry_msgs::msg::GimbalState::MODE_ZERO_FORCE;
    TargetGate gate_;
    TargetVerdict last_verdict_ = TargetVerdict::kStale;

    Pid yaw_angle_pid_, pitch_angle_pid_, yaw_vel_pid_, pitch_vel_pid_;
    std::map<std::string, Pid::Gains> g_;
    ParamBridge params_{this};
    LoopTester tuner_;

    sentry_msgs::msg::RemoteControl rc_{};
    rclcpp::Time motor_stamp_{0, 0, RCL_ROS_TIME};
    rclcpp::Time rc_stamp_{0, 0, RCL_ROS_TIME};
    rclcpp::Time rc_valid_stamp_{0, 0, RCL_ROS_TIME};
    sentry_msgs::msg::Attitude attitude_{};
    rclcpp::Time attitude_stamp_{0, 0, RCL_ROS_TIME};
    sentry_msgs::msg::SentryCommand command_{};

    std::chrono::steady_clock::time_point last_time_;

    rclcpp::Publisher<sentry_msgs::msg::MotorCommandArray>::SharedPtr cmd_pub_;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr ff_sub_;
    rclcpp::Publisher<sentry_msgs::msg::GimbalState>::SharedPtr state_pub_;
    rclcpp::Subscription<sentry_msgs::msg::DjiMotorStateArray>::SharedPtr motor_sub_;
    rclcpp::Subscription<sentry_msgs::msg::Attitude>::SharedPtr attitude_sub_;
    rclcpp::Subscription<sentry_msgs::msg::RemoteControl>::SharedPtr rc_sub_;
    rclcpp::Subscription<sentry_msgs::msg::SentryCommand>::SharedPtr command_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace sentry_control

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<sentry_control::GimbalControllerNode>());
    rclcpp::shutdown();
    return 0;
}
