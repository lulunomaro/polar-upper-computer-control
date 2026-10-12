#pragma once

// =============================================================================
//  target_gate.hpp —— 上游自瞄目标的"安全门"
//
//  为什么需要这个文件（实车踩过的坑）：
//
//    实车那份 C 板代码（StandardRobotpp rmul26_sentineil fork）里，
//    上位机报文是**带** tracking（是否锁定）标志位的：
//        usb_typdef.h:625        struct { bool tracking; } tracking;
//        usb_task.c:1220         ROBOT_CMD_DATA.tracking.tracking = ...;
//        usb_task.c:1343         inline bool GetSCcmdtracking(void) { ... }
//    但是：
//        - supervisory_computer_cmd.h 里没有声明 GetSCcmdtracking()
//        - 全工程 grep 只有定义处 1 个匹配，**零调用**
//        - 云台 aim_mode 只在"上电穿越"里被写过，稳态永远是 TRACKING
//    结果就是云台无条件跟随 GetScCmdGimbalAngle() 返回的任何值：
//        gimbal_yaw_pitch_direct.c:380-392
//            reference.yaw = loop_fp32_constrain(GetScCmdGimbalAngle(AX_YAW), -PI, PI);
//    自瞄丢目标后上位机吐出的脏值（保留上一帧 / 置 0 / NaN / Inf）被当成合法目标，
//    角度环误差一步到 13 rad/s 上限、角速度环再直接打满 30000 电流 =>
//    云台"大幅度甩一下，而且完全丢掉目标"。
//
//    这个文件把"哪个上游目标可以信"收敛到一处**可单元测试**的逻辑：
//        1. 时间   报文必须新鲜（超时 -> 不再朝旧目标顶）
//        2. 语义   tracking / upstream_valid 必须为真
//        3. 数值   必须是有限值，且落在物理可能范围内
//        4. 速率   参考角按最大角速度爬过去，绝不把阶跃直接喂给角度环
//
//    第 4 条是关键：旧代码把"阶跃"当目标，角度环输出瞬间饱和，
//    角速度环随即满电流。速率限制后角度环误差恒小，不会再甩。
//
//  详见 docs/AIM_SAFETY.md
// =============================================================================

#include <cmath>
#include <cstdlib>

namespace sentry_control {

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kTwoPi = 6.28318530717958647692;

// -----------------------------------------------------------------------------
//  安全地把角度规整到 [-pi, pi]
//
//  ⚠️ 原 C 板的 loop_fp32_constrain（components/algorithm/user_lib.c）是：
//        if (Input > maxValue) { while (Input > maxValue) Input -= len; }
//    输入 +Inf 时 Inf - 2*pi == Inf，**死循环**，云台任务直接挂死
//    （FreeRTOS 里表现为云台卡住不动 / 看门狗复位）。
//    输入 1e30 这种"除零附近算出来"的有限值也要跑约 1e29 次，等效挂死。
//
//    std::remainder 对 Inf/NaN 返回 NaN，所以先挡掉非有限值就不会有问题。
// -----------------------------------------------------------------------------
[[nodiscard]] inline double wrap_pi(double a) {
    if (!std::isfinite(a))
        return 0.0;
    return std::remainder(a, kTwoPi);
}

// -----------------------------------------------------------------------------
//  判定结果
// -----------------------------------------------------------------------------
enum class TargetVerdict {
    kOk,          // 可以用
    kStale,       // 上游报文超时（崩溃 / 卡死 / 丢包）
    kNotTracking, // 上游明确表示没锁定
    kInvalid,     // 上游标记无效，或出现 NaN / Inf
    kOutOfRange,  // 数值超出物理可能范围（几乎肯定是错帧 / 坐标系搞错）
};

[[nodiscard]] inline const char* to_string(TargetVerdict v) {
    switch (v) {
    case TargetVerdict::kOk:
        return "ok";
    case TargetVerdict::kStale:
        return "stale";
    case TargetVerdict::kNotTracking:
        return "not_tracking";
    case TargetVerdict::kInvalid:
        return "invalid";
    case TargetVerdict::kOutOfRange:
        return "out_of_range";
    }
    return "unknown";
}

// -----------------------------------------------------------------------------
//  门限参数
// -----------------------------------------------------------------------------
struct TargetGateParams {
    // 上游报文最大年龄。超时说明自瞄/导航/决策节点崩了或卡了，
    // 此时绝不能用最后一帧继续顶（实车 USB_OFFLINE 信号就是这么被浪费掉的）。
    double timeout_sec = 0.30;

    // 参考 yaw 的最大变化率 (rad/s)。
    //   必须 > 底盘小陀螺角速度（chassis spin_velocity，默认 6 rad/s），
    //   否则小陀螺转起来时自瞄跟不上。
    //   但也不能设成"无限制"，否则又回到"阶跃 -> 满电流"的老问题。
    double max_slew_rad_s = 10.0;

    // 参考 pitch 的最大变化率 (rad/s)。俯仰行程只有约 0.9 rad，
    // 但齿隙/摩擦和 yaw 完全不同，单独给一个更保守的速率。
    double max_slew_pitch_rad_s = 6.0;

    // 原始 yaw 的合法范围。给到 pi 一点余量，容忍上游用 [0, 2pi) 之类的约定；
    // 再大就基本可以断定是错帧（实车曾出现过几十上百弧度的值）。
    double yaw_limit_rad = 4.0;

    // 原始 pitch 的合法范围 (rad)。±1.4 rad ≈ ±80 度。
    double pitch_limit_rad = 1.40;
};

class TargetGate {
public:
    TargetGate() = default;
    explicit TargetGate(const TargetGateParams& p) : p_(p) {}

    void set_params(const TargetGateParams& p) { p_ = p; }
    [[nodiscard]] const TargetGateParams& params() const { return p_; }

    // 纯判定，无状态。
    // age_sec <= 0 或非有限值视为超时（宁可退回搜索，也不要朝脏目标顶）。
    [[nodiscard]] TargetVerdict check(double raw_yaw, double raw_pitch, bool tracking,
                                      bool upstream_valid, double age_sec) const {
        if (!std::isfinite(age_sec) || age_sec < 0.0 || age_sec > p_.timeout_sec)
            return TargetVerdict::kStale;
        if (!upstream_valid)
            return TargetVerdict::kInvalid;
        if (!tracking)
            return TargetVerdict::kNotTracking;
        if (!std::isfinite(raw_yaw) || !std::isfinite(raw_pitch))
            return TargetVerdict::kInvalid;
        if (std::abs(raw_yaw) > p_.yaw_limit_rad ||
            std::abs(raw_pitch) > p_.pitch_limit_rad)
            return TargetVerdict::kOutOfRange;
        return TargetVerdict::kOk;
    }

    // 把参考角按给定最大角速度爬到 target，走最短路径（±pi 附近不绕远）。
    // dt 非法或 <= 0 时原样返回 current —— 宁可不动。
    //
    // ⚠️ 非有限输入**原样返回 current，绝不折成 0**：
    //    把 NaN 折成 0.0 等于"命令云台转回正前方"，正是实车
    //    "丢目标后大幅度甩云台"那一类事故的成因。NaN 必须一路
    //    传到 PID（Pid::calc_error 会判非有限并本周期不出力）。
    [[nodiscard]] static double slew_toward_rate(double current, double target, double dt,
                                                double max_rate) {
        if (!std::isfinite(current) || !std::isfinite(target))
            return current;
        if (!std::isfinite(dt) || dt <= 0.0 || !std::isfinite(max_rate) || max_rate <= 0.0)
            return current;
        const double max_step = max_rate * dt;
        const double delta = wrap_pi(target - current);
        if (std::abs(delta) <= max_step)
            return wrap_pi(current + delta);
        return wrap_pi(current + std::copysign(max_step, delta));
    }

    // 线性轴版本：**不做 wrap**。
    //   pitch 是线性轴（机械行程只有约 1.28 rad）。用 wrap_pi 算"最短路径"
    //   在 |target-current| > pi 时会朝**反方向**绕大圈。现在 pitch 限位
    //   (±1.4) 刚好压得住，但只要把 aim_pitch_limit_rad 放大到 > pi，
    //   就会立刻变成"云台朝反方向猛冲"的 bug，所以单独留一个线性版本。
    [[nodiscard]] static double slew_toward_rate_linear(double current, double target, double dt,
                                                       double max_rate) {
        if (!std::isfinite(current) || !std::isfinite(target))
            return current;
        if (!std::isfinite(dt) || dt <= 0.0 || !std::isfinite(max_rate) || max_rate <= 0.0)
            return current;
        const double max_step = max_rate * dt;
        const double delta = target - current;
        if (std::abs(delta) <= max_step)
            return target;
        return current + std::copysign(max_step, delta);
    }

    // yaw 用 max_slew_rad_s（圆周轴，走最短路径）
    [[nodiscard]] double slew_toward(double current, double target, double dt) const {
        return slew_toward_rate(current, target, dt, p_.max_slew_rad_s);
    }

    // pitch 用 max_slew_pitch_rad_s（线性轴，不 wrap）
    [[nodiscard]] double slew_pitch_toward(double current, double target, double dt) const {
        return slew_toward_rate_linear(current, target, dt, p_.max_slew_pitch_rad_s);
    }

    // 搜索扫描：以 peak_rate 为峰值角速度、amplitude 为半幅的正弦扫掠。
    // 返回该时刻的 yaw 目标（再用 slew_toward 跟上去）。
    [[nodiscard]] static double search_target(double phase_rad, double amplitude) {
        if (!std::isfinite(phase_rad) || !std::isfinite(amplitude))
            return 0.0;
        return std::sin(phase_rad) * amplitude;
    }

    // 正弦扫掠的相位推进量：想得到峰值角速度 v，
    // 需要 d(phase)/dt = v / amplitude。
    [[nodiscard]] static double search_phase_step(double peak_rate, double amplitude,
                                                 double dt) {
        // dt <= 0 直接不动（否则相位会倒退，扫描变成反向）
        if (!std::isfinite(peak_rate) || !std::isfinite(amplitude) || !std::isfinite(dt) ||
            dt <= 0.0)
            return 0.0;
        if (std::abs(amplitude) < 1e-6)
            return 0.0;
        return (peak_rate / std::abs(amplitude)) * dt;
    }

private:
    TargetGateParams p_{};
};

}  // namespace sentry_control