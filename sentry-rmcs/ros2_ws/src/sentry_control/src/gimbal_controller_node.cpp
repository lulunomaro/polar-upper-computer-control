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
#include <sentry_msgs/msg/attitude.hpp>
#include <sentry_msgs/msg/dji_motor_state_array.hpp>
#include <sentry_msgs/msg/gimbal_state.hpp>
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

        // ---- 上电安全门（默认全关）----
        enable_output_ = declare_parameter("enable_output", false);
        require_arm_cycle_ = declare_parameter("require_arm_cycle", true);
        // 仅台架：跳过遥控器在线/中档检查。默认 false，交付包绝不开启。
        bench_no_rc_ = declare_parameter("bench_no_rc", false);
        feedback_timeout_sec_ = declare_parameter("feedback_timeout_sec", 0.10);
        max_abs_feedback_vel_ = declare_parameter("max_abs_feedback_vel", 20.0);
        // 输出力矩变化率限制 [N·m/s]（0 = 不限速，仅调试用）
        max_torque_slew_ = declare_parameter("max_torque_slew_nm_s", 4.0);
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
        pitch_mid_ = declare_parameter("pitch_mid", 2.732);
        pitch_upper_ = declare_parameter("pitch_upper_limit", 0.24);
        pitch_lower_ = declare_parameter("pitch_lower_limit", -0.66);

        rc_deadband_ = declare_parameter("rc_deadband", 20.0);
        mouse_sensitivity_ = declare_parameter("mouse_sensitivity", 200000.0);
        rc_sensitivity_ = declare_parameter("rc_sensitivity", 100000.0);

        // ---- 自瞄搜索扫描 ----
        // search_velocity 是扫描的**峰值角速度** (rad/s)，search_range 是半幅 (rad)。
        // 旧版把它当"相位速率"用 (0.015)，峰值角速度只有 search_range*0.015 ≈ 0.018 rad/s，
        // 10 秒才动 10 度，等于不扫描。
        search_velocity_ = declare_parameter("search_velocity", 0.8);
        search_range_ = declare_parameter("search_range", 1.2);
        search_hold_sec_ = declare_parameter("search_hold_sec", 0.8);
        // 首轮上电安全上限：原满量程 2.223 N·m 的 10%。
        // 方向/符号验证通过后，再由 yaml 或 ros2 param set 放大。
        max_gimbal_torque_ = declare_parameter("max_gimbal_torque", 0.2223);
        command_timeout_sec_ = declare_parameter("command_timeout_sec", 0.3);

        // ---- 自瞄目标安全门（详见 include/sentry_control/target_gate.hpp）----
        TargetGateParams gp;
        gp.timeout_sec = command_timeout_sec_;
        gp.max_slew_rad_s = declare_parameter("aim_max_slew_rad_s", 10.0);
        gp.max_slew_pitch_rad_s = declare_parameter("aim_max_slew_pitch_rad_s", 6.0);
        gp.yaw_limit_rad = declare_parameter("aim_yaw_limit_rad", 4.0);
        gp.pitch_limit_rad = declare_parameter("aim_pitch_limit_rad", 1.40);
        gate_.set_params(gp);

        g_["yaw_angle"] = make_gains(*this, "yaw_angle", 15.0, 0.008, 0.15, 13.0, 1.0);
        g_["pitch_angle"] = make_gains(*this, "pitch_angle", 15.0, 0.01, 0.3, 15.0, 2.0);
        g_["yaw_velocity"] = make_gains(*this, "yaw_velocity", 1.48200, 1.4820e-4, 7.4100e-5, 2.2230, 0.88920);
        g_["pitch_velocity"] = make_gains(*this, "pitch_velocity", 0.237120, 1.48200e-3, 2.74170e-3, 2.2230, 1.63020);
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
        params_.on("yaw_mid", [this](const rclcpp::Parameter& p) { yaw_mid_ = p.as_double(); });
        params_.on("pitch_mid", [this](const rclcpp::Parameter& p) { pitch_mid_ = p.as_double(); });
        params_.on("pitch_upper_limit",
                   [this](const rclcpp::Parameter& p) { pitch_upper_ = p.as_double(); });
        params_.on("pitch_lower_limit",
                   [this](const rclcpp::Parameter& p) { pitch_lower_ = p.as_double(); });
        params_.on("enable_output", [this](const rclcpp::Parameter& p) {
            enable_output_ = p.as_bool();
            armed_ = enable_output_ && !require_arm_cycle_;
            fault_latched_ = false;
            reset_pids();
        });
        params_.on("require_arm_cycle", [this](const rclcpp::Parameter& p) {
            require_arm_cycle_ = p.as_bool();
            armed_ = enable_output_ && !require_arm_cycle_;
        });
        params_.on("bench_no_rc", [this](const rclcpp::Parameter& p) {
            bench_no_rc_ = p.as_bool();
            if (!bench_no_rc_)
                armed_ = false;
            RCLCPP_WARN(get_logger(), "bench_no_rc=%s（仅限台架）",
                        bench_no_rc_ ? "true" : "false");
        });
        params_.on("max_abs_feedback_vel", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v <= 0.5 || v > 100.0)
                throw std::invalid_argument("max_abs_feedback_vel out of range");
            max_abs_feedback_vel_ = v;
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
        params_.on("yaw_imu_sign", [this](const rclcpp::Parameter& p) { yaw_imu_sign_ = p.as_double(); });
        params_.on("pitch_imu_sign", [this](const rclcpp::Parameter& p) { pitch_imu_sign_ = p.as_double(); });
        params_.on("yaw_output_sign", [this](const rclcpp::Parameter& p) { yaw_output_sign_ = p.as_double(); });
        params_.on("pitch_output_sign",
                   [this](const rclcpp::Parameter& p) { pitch_output_sign_ = p.as_double(); });
        // 力矩变化率限制 + pitch 重力前馈：台架辨识/调参要走热更新
        params_.on("max_torque_slew_nm_s",
                   [this](const rclcpp::Parameter& p) { max_torque_slew_ = p.as_double(); });
        params_.on("pitch_gravity_ff_cos",
                   [this](const rclcpp::Parameter& p) { pitch_gravity_ff_cos_ = p.as_double(); });
        params_.on("pitch_gravity_ff_sin",
                   [this](const rclcpp::Parameter& p) { pitch_gravity_ff_sin_ = p.as_double(); });
        params_.on("search_velocity",
                   [this](const rclcpp::Parameter& p) { search_velocity_ = p.as_double(); });
        params_.on("search_range", [this](const rclcpp::Parameter& p) { search_range_ = p.as_double(); });
        params_.on("search_hold_sec",
                   [this](const rclcpp::Parameter& p) { search_hold_sec_ = p.as_double(); });
        params_.on("max_gimbal_torque", [this](const rclcpp::Parameter& p) {
            const double v = p.as_double();
            if (!std::isfinite(v) || v <= 0.0 || v > 2.223)
                throw std::invalid_argument("max_gimbal_torque out of range (0, 2.223]");
            max_gimbal_torque_ = v;
            reset_pids();
        });
        params_.on("command_timeout_sec", [this](const rclcpp::Parameter& p) {
            command_timeout_sec_ = p.as_double();
            auto gp = gate_.params();
            gp.timeout_sec = command_timeout_sec_;
            gate_.set_params(gp);
        });
        params_.on("aim_max_slew_rad_s", [this](const rclcpp::Parameter& p) {
            auto gp = gate_.params();
            gp.max_slew_rad_s = p.as_double();
            gate_.set_params(gp);
        });
        params_.on("aim_max_slew_pitch_rad_s", [this](const rclcpp::Parameter& p) {
            auto gp = gate_.params();
            gp.max_slew_pitch_rad_s = p.as_double();
            gate_.set_params(gp);
        });
        params_.on("aim_yaw_limit_rad", [this](const rclcpp::Parameter& p) {
            auto gp = gate_.params();
            gp.yaw_limit_rad = p.as_double();
            gate_.set_params(gp);
        });
        params_.on("aim_pitch_limit_rad", [this](const rclcpp::Parameter& p) {
            auto gp = gate_.params();
            gp.pitch_limit_rad = p.as_double();
            gate_.set_params(gp);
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
        command_sub_ = create_subscription<sentry_msgs::msg::SentryCommand>(
            "/sentry/command", rclcpp::QoS(10),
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

            // online 与 NaN 双重检查（RMCS 约定：NaN = 无效）
            if (m.motor_id == static_cast<uint8_t>(yaw_id_)) {
                const bool ok = m.online && std::isfinite(m.angle) && std::isfinite(m.velocity);
                yaw_valid_ = ok;
                if (ok) {
                    yaw_angle_motor_ = m.angle;
                    yaw_vel_motor_ = m.velocity;
                }
            } else if (m.motor_id == static_cast<uint8_t>(pitch_id_)) {
                const bool ok = m.online && std::isfinite(m.angle) && std::isfinite(m.velocity);
                pitch_valid_ = ok;
                if (ok) {
                    pitch_angle_motor_ = m.angle;
                    pitch_vel_motor_ = m.velocity;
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

    void select_velocity_feedback() {
        if (use_imu_velocity()) {
            yaw_vel_fdb_ = yaw_imu_sign_ * attitude_.yaw_vel;
            pitch_vel_fdb_ = pitch_imu_sign_ * attitude_.pitch_vel;
        } else {
            yaw_vel_fdb_ = yaw_vel_motor_;
            pitch_vel_fdb_ = pitch_vel_motor_;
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
        yaw_imu_zero_ = wrap_pi(
            static_cast<double>(attitude_.yaw) -
            wrap_pi(yaw_angle_motor_ - yaw_mid_));
        pitch_imu_zero_ = static_cast<double>(attitude_.pitch) -
                          wrap_pi(pitch_angle_motor_ - pitch_mid_);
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
        if ((!rc_online() && !bench_no_rc_) || !yaw_valid_ || !pitch_valid_)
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
        double dt = std::chrono::duration<double>(t - last_time_).count();
        last_time_ = t;
        if (dt <= 0.0 || dt > 0.5)
            dt = 1.0 / control_rate_;

        // ---- 1. 模式判定（优先级：掉线/解析错误 > 下档安全 > 上/中档）----
        // ET08A：rc.s[0] 是 SC（云台模式），rc.s[1] 是 SB。
        //       SC 下=安全，中=IMU，上=自瞄。不要拿 SB 当云台安全开关。
        uint8_t mode = sentry_msgs::msg::GimbalState::MODE_ZERO_FORCE;
        const bool rc_ok = rc_online() || bench_no_rc_;
        const int sw = bench_no_rc_ ? 3 : (rc_ok ? rc_.s[0] : -1);
        if (!rc_ok) {
            mode = sentry_msgs::msg::GimbalState::MODE_RC_ERR;
            // 遥控器掉线后重新要求一次完整的下档保持 + 离开下档。
            if (require_arm_cycle_)
                armed_ = false;
            arm_seen_down_ = false;
            arm_hold_elapsed_ = 0.0;
            last_sw_ = -1;
        } else if (sw == 2) {                 // 下档：安全档
            mode = sentry_msgs::msg::GimbalState::MODE_ZERO_FORCE;
            initialized_ = false;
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
            }
            last_sw_ = 2;
        } else if (sw != 1 && sw != 3) {      // 遥控器解析异常：绝不猜模式
            mode = sentry_msgs::msg::GimbalState::MODE_ERROR;
            initialized_ = false;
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
            search_center_yaw_ = current_yaw();
            init_elapsed_ = 0.0;
            last_verdict_ = TargetVerdict::kStale;
            if (mode == sentry_msgs::msg::GimbalState::MODE_IMU ||
                mode == sentry_msgs::msg::GimbalState::MODE_AUTO_AIM) {
                ref_yaw_ = current_yaw();
                ref_pitch_ = current_pitch();
            }
            last_mode_ = mode;
        }

        // ---- 2. 更新目标角度 ----
        switch (mode) {
        case sentry_msgs::msg::GimbalState::MODE_INIT: {
            // INIT 阶段 current_yaw/pitch 还没锁 IMU 零位，因此自动退回
            // 电机编码器角，把机械中值作为 0 点。到位稳定后才锁 IMU 零位。
            ref_yaw_ = 0.0;
            ref_pitch_ = 0.0;
            const double dy = wrap_pi(ref_yaw_ - current_yaw());
            const double dp = ref_pitch_ - current_pitch();
            if (std::abs(dy) < 0.02 && std::abs(dp) < 0.02 &&
                std::abs(yaw_vel_fdb_) < 0.05 && std::abs(pitch_vel_fdb_) < 0.05) {
                if (latch_imu_zero()) {
                    initialized_ = true;
                    reset_pids();
                }
            } else {
                init_elapsed_ += dt;
                if (init_elapsed_ > init_timeout_sec_) {
                    fault_latched_ = true;
                    reset_pids();
                    RCLCPP_ERROR(get_logger(),
                                 "云台 INIT 超时（%.2f s），已锁死输出；"
                                 "回到下档保持 %.2fs 可复位",
                                 init_timeout_sec_, arm_hold_sec_);
                }
            }
            break;
        }
        case sentry_msgs::msg::GimbalState::MODE_IMU: {
            // 遥控器 + 鼠标控制（增量式）
            const double dy = (rc_.ch[0] / rc_sensitivity_ + rc_.mouse_x / mouse_sensitivity_);
            const double dp = (rc_.ch[1] / rc_sensitivity_ + rc_.mouse_y / mouse_sensitivity_);
            ref_yaw_ = wrap_pi(ref_yaw_ - dy);
            ref_pitch_ = std::clamp(ref_pitch_ - dp, pitch_lower_, pitch_upper_);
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
                if (last_verdict_ != TargetVerdict::kOk)
                    reset_pids();
                // ⚠️ 关键修复：**不能**把 ref_yaw_ 直接赋成目标角。
                //    赋值等于给角度环一个阶跃 -> 角度环输出瞬间顶到
                //    max_out(13 rad/s) -> 角速度环随即满电流 30000。
                //    实车"大幅度甩云台、完全丢掉目标"就是这么来的
                //    （原 C 板 gimbal_yaw_pitch_direct.c:380 直接把上位机角度当 setpoint）。
                //    这里改成按 aim_max_slew_rad_s 爬过去。
                target_yaw_ = static_cast<double>(command_.gimbal_yaw);
                target_pitch_ = std::clamp(static_cast<double>(command_.gimbal_pitch),
                                           pitch_lower_, pitch_upper_);
                ref_yaw_ = gate_.slew_toward(ref_yaw_, target_yaw_, dt);
                ref_pitch_ = gate_.slew_pitch_toward(ref_pitch_, target_pitch_, dt);
                aim_mode_ = sentry_msgs::msg::GimbalState::AIM_TRACKING;
            } else {
                // 丢目标 / 上游超时 / tracking=false / NaN / 越界。
                // 关键：先原地保持 search_hold_sec，再以"丢目标时所在位置"为中心扫掠。
                // 旧版直接以绝对 0 为中心扫，目标丢失瞬间会把云台拉回正前方，
                // 表现就是大幅甩一下、彻底丢失目标。
                if (last_verdict_ == TargetVerdict::kOk) {
                    // 丢失目标瞬间先清两个环，否则旧积分会继续推动云台。
                    reset_pids();
                    search_phase_ = 0.0;
                    search_hold_elapsed_ = 0.0;
                    search_center_yaw_ = current_yaw();
                }
                aim_mode_ = sentry_msgs::msg::GimbalState::AIM_SEARCHING;
                if (search_hold_elapsed_ < search_hold_sec_) {
                    search_hold_elapsed_ += dt;
                    // 原地保持：角度误差置零，不往任何新目标走
                    ref_yaw_ = current_yaw();
                    ref_pitch_ = current_pitch();
                } else {
                    search_phase_ += TargetGate::search_phase_step(
                        search_velocity_, search_range_, dt);
                    const double sweep = wrap_pi(
                        search_center_yaw_ +
                        TargetGate::search_target(search_phase_, search_range_));
                    ref_yaw_ = gate_.slew_toward(ref_yaw_, sweep, dt);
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

        const bool output_on = output_active(mode);
        if (!output_on) {
            // 无力 / 掉线 / 未使能 / 未解锁 / 故障：清 PID，绝不保留旧积分
            reset_pids();
            init_elapsed_ = 0.0;
            search_phase_ = 0.0;
            last_verdict_ = TargetVerdict::kStale;
            // 无力期间把"上一周期力矩"清零，下次使能也从 0 平滑上升
            yaw_out_prev_ = 0.0;
            pitch_out_prev_ = 0.0;
            pitch_ff_ = 0.0;
        } else if (yaw_valid_ && pitch_valid_) {
            tuner_.check_watchdog();
            select_velocity_feedback();

            // 软件超速保护：正反馈/符号错误时立刻锁死输出，直到回到下档。
            if (std::abs(yaw_vel_fdb_) > max_abs_feedback_vel_ ||
                std::abs(pitch_vel_fdb_) > max_abs_feedback_vel_) {
                fault_latched_ = true;
                reset_pids();
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 500,
                                      "云台反馈速度超限，已锁死输出 "
                                      "(yaw=%.2f pitch=%.2f rad/s > %.2f)",
                                      yaw_vel_fdb_, pitch_vel_fdb_,
                                      max_abs_feedback_vel_);
            }

            // 角度环（可被 tuner 直接覆盖目标角）
            // ⚠️ 注入值也必须限速：直接阶跃会让角度环瞬间要求一个大角速度，
            //    在重力/静摩擦大的 pitch 轴上就是卡顿 + 砸回。
            const double inj_yaw = tuner_.value("gimbal_yaw_angle", ref_yaw_);
            const double inj_pitch = tuner_.value("gimbal_pitch_angle", ref_pitch_);
            ref_yaw_ = gate_.slew_toward(ref_yaw_, inj_yaw, dt);
            ref_pitch_ = gate_.slew_pitch_toward(ref_pitch_, inj_pitch, dt);

            const double yaw_err = wrap_pi(ref_yaw_ - current_yaw());
            const double pitch_err = ref_pitch_ - current_pitch();

            double yaw_vel_ref = yaw_angle_pid_.calc_error(yaw_err, dt);
            double pitch_vel_ref = pitch_angle_pid_.calc_error(pitch_err, dt);
            tuner_.publish("gimbal_yaw_angle", ref_yaw_, current_yaw(), yaw_vel_ref);
            tuner_.publish("gimbal_pitch_angle", ref_pitch_, current_pitch(), pitch_vel_ref);

            // 角速度环（可被 tuner 直接覆盖目标角速度）
            yaw_vel_ref = tuner_.value("gimbal_yaw_vel", yaw_vel_ref);
            pitch_vel_ref = tuner_.value("gimbal_pitch_vel", pitch_vel_ref);

            if (!fault_latched_) {
                yaw_current = yaw_vel_pid_.calc(yaw_vel_ref, yaw_vel_fdb_, dt);
                pitch_current = pitch_vel_pid_.calc(pitch_vel_ref, pitch_vel_fdb_, dt);

                // 重力前馈：炮管下重，单靠 P 硬顶必然在静摩擦/机械止点附近卡顿。
                // 系数由慢速开环斜坡辨识（cos 项模拟力臂，sin 项修偏心）。
                const double th = current_pitch();
                pitch_ff_ = pitch_gravity_ff_cos_ * std::cos(th) +
                            pitch_gravity_ff_sin_ * std::sin(th);

                // 力矩变化率限制：任何激励（阶跃 / 丢目标 / 符号接反）都不会变成
                // 一次性大力矩冲击。dt 用实测控制周期。
                const double max_d = max_torque_slew_ * dt;
                yaw_current = slew_limited(yaw_current, yaw_out_prev_, max_d);
                pitch_current = slew_limited(pitch_current + pitch_ff_, pitch_out_prev_, max_d);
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
        const bool active = output_active(mode);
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
        state_pub_->publish(st);

        if (debug_feedback_) {
            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 1000,
                "[fb] motor yaw=%.3f pitch=%.3f | motor w=%.3f/%.3f | "
                "imu yaw=%.3f pitch=%.3f | imu w=%.3f/%.3f | rc s0(SC)=%d s1(SB)=%d | active=%d armed=%d fault=%d",
                yaw_angle_motor_, pitch_angle_motor_, yaw_vel_motor_, pitch_vel_motor_,
                attitude_.yaw, attitude_.pitch, attitude_.yaw_vel, attitude_.pitch_vel,
                rc_.s[0], rc_.s[1], active ? 1 : 0, armed_ ? 1 : 0, fault_latched_ ? 1 : 0);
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
    double control_rate_ = 500.0;
    double yaw_mid_ = -0.5, pitch_mid_ = 2.732;
    double pitch_upper_ = 0.24, pitch_lower_ = -0.66;
    double rc_deadband_ = 20.0, mouse_sensitivity_ = 200000.0, rc_sensitivity_ = 100000.0;
    double search_velocity_ = 0.8, search_range_ = 1.2, search_hold_sec_ = 0.8;
    double max_gimbal_torque_ = 0.2223;
    double command_timeout_sec_ = 0.3;
    bool enable_output_ = false;
    bool require_arm_cycle_ = true;
    bool bench_no_rc_ = false;
    bool armed_ = false;
    bool fault_latched_ = false;
    bool debug_feedback_ = true;
    double feedback_timeout_sec_ = 0.10;
    double max_abs_feedback_vel_ = 20.0;
    double max_torque_slew_ = 4.0;          // N·m/s，输出力矩变化率限制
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
    std::string angle_feedback_source_ = "imu";
    std::string velocity_feedback_source_ = "imu";
    double yaw_imu_sign_ = 1.0, pitch_imu_sign_ = 1.0;
    double yaw_output_sign_ = 1.0, pitch_output_sign_ = 1.0;
    rclcpp::Time command_stamp_{0, 0, RCL_ROS_TIME};

    // ---- 状态 ----
    double yaw_angle_motor_ = 0.0, pitch_angle_motor_ = 0.0;
    double yaw_vel_motor_ = 0.0, pitch_vel_motor_ = 0.0;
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
    double search_center_yaw_ = 0.0;
    uint8_t aim_mode_ = sentry_msgs::msg::GimbalState::AIM_SEARCHING;
    uint8_t last_mode_ = sentry_msgs::msg::GimbalState::MODE_ZERO_FORCE;
    TargetGate gate_;
    TargetVerdict last_verdict_ = TargetVerdict::kStale;

    Pid yaw_angle_pid_, pitch_angle_pid_, yaw_vel_pid_, pitch_vel_pid_;
    std::map<std::string, Pid::Gains> g_;
    ParamBridge params_{this};
    LoopTester tuner_;

    sentry_msgs::msg::RemoteControl rc_{};
    rclcpp::Time rc_stamp_{0, 0, RCL_ROS_TIME};
    rclcpp::Time rc_valid_stamp_{0, 0, RCL_ROS_TIME};
    sentry_msgs::msg::Attitude attitude_{};
    rclcpp::Time attitude_stamp_{0, 0, RCL_ROS_TIME};
    sentry_msgs::msg::SentryCommand command_{};

    std::chrono::steady_clock::time_point last_time_;

    rclcpp::Publisher<sentry_msgs::msg::MotorCommandArray>::SharedPtr cmd_pub_;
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