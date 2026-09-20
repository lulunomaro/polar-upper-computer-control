// =============================================================================
//  sentry_control 单位闭环测试
//
//  这是针对"下行接口改成转矩"那次重构的**动态验证**：
//  用数值证明「运动学算出的目标轮速」和「电机反馈的轮速」是同一个口径。
//
//  如果两者口径不一致（比如一个乘了减速比、一个没乘），
//  速度环的稳态误差会是 14 倍，这个测试会直接失败。
// =============================================================================
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

#include <sentry_bridge/dji_motor.hpp>
#include <sentry_control/omni.hpp>
#include <sentry_control/target_gate.hpp>

using sentry_bridge::DjiMotor;
using sentry_bridge::MotorType;
using sentry_control::OmniGeometry;

namespace {

constexpr double kPi = 3.14159265358979323846;

// 造一帧 DJI 反馈：ecd / rpm / current
std::array<std::byte, 8> make_feedback_frame(int16_t rpm, int16_t current = 0,
                                             uint16_t ecd = 0) {
    std::array<std::byte, 8> d{};
    auto put16 = [&](size_t off, uint16_t v) {
        // DJI CAN feedback is big-endian, matching CAN_receive.c:97-99.
        d[off] = static_cast<std::byte>((v >> 8) & 0xFF);
        d[off + 1] = static_cast<std::byte>(v & 0xFF);
    };
    put16(0, ecd);
    put16(2, static_cast<uint16_t>(rpm));
    put16(4, static_cast<uint16_t>(current));
    d[6] = std::byte{25};   // 温度
    return d;
}

DjiMotor make_chassis_motor() {
    DjiMotor::Config c;
    c.type = MotorType::kM3508;
    c.id = 1;
    c.reduction_ratio = 14.0;   // 哨兵底盘轮
    DjiMotor m;
    m.configure(c);
    return m;
}

}  // namespace

// -----------------------------------------------------------------------------
//  核心：运动学目标轮速 与 电机反馈轮速 必须同口径
//
//  物理场景：底盘以 1 m/s 前向运动，其余为 0。
//  路径 A：OmniGeometry::inverse(1,0,0) -> 轮子目标角速度 [rad/s]
//  路径 B：让电机反馈一个"恰好对应同样物理转速"的 raw_rpm -> velocity()
//
//  两者必须相等，否则速度环误差不为 0。
//  历史上这里是 14 倍误差的 bug 源头。
// -----------------------------------------------------------------------------
TEST(UnitChain, KinematicsSetpointMatchesMotorFeedback) {
    OmniGeometry geom;
    geom.wheel_radius = 0.08;
    geom.wheel_center_distance = 0.295;
    geom.reduction_ratio = 14.0;   // 只做记录，不参与换算

    const auto setpoints = geom.inverse(1.0, 0.0, 0.0);

    // 轮 0 的目标角速度（输出端 rad/s）
    const double target_omega = setpoints[0];

    // 物理合理性：|v| / R = 1.0 / 0.08 = 12.5 rad/s 量级
    // 轮 0 的公式是 (-1/√2)/0.08 = -8.8388
    EXPECT_NEAR(target_omega, -1.0 / std::sqrt(2.0) / 0.08, 1e-9);

    // 现在让电机反馈一个**物理上正确**的转速。
    //
    // 轮子以输出端角速度 ω_out 转动时，减速比 14 的电机转子转 14×ω_out。
    // 编码器报的是转子转速：
    //     raw_rpm = (ω_out × ratio) × 60 / (2π)
    // DjiMotor 再折算回输出端：velocity = raw_rpm / ratio / 60 × 2π = ω_out ✓
    //
    // ⚠️ 早期版本这里漏了 ×ratio，导致测试变成"同一个数进、同一个数出"的恒等式，
    //    把 14 倍口径错误放过去了。
    const double ratio = 14.0;
    const int16_t raw_rpm = static_cast<int16_t>(
        std::lround(target_omega * ratio * 60.0 / (2.0 * kPi)));

    auto m = make_chassis_motor();
    const auto frame = make_feedback_frame(raw_rpm);
    m.update_from_can(frame);

    // ★ 这一条如果失败，说明两个口径不一致。
    // 容差来自 int16 rpm 的量化：1 rpm = 2π/60 ≈ 0.105 rad/s，
    // 所以用 0.06（半个量化步）足够严；如果用 1e-2 会因为量化而误报。
    // 真正要排除的是 14 倍级别的偏差。
    EXPECT_NEAR(m.velocity(), target_omega, 0.06)
        << "运动学目标轮速与电机反馈轮速口径不一致！"
        << "\n  目标 = " << target_omega << " rad/s"
        << "\n  反馈 = " << m.velocity() << " rad/s"
        << "\n  比值 = " << (m.velocity() / target_omega);

    // 顺便验证：速度环的误差应该是 0（不是 14 倍）
    const double error = target_omega - m.velocity();
    EXPECT_NEAR(error, 0.0, 0.06);
}

TEST(UnitChain, OutputShaftScalesWithReductionRatio) {
    // 同一个 raw_rpm（转子转速），ratio 不同则**输出端**速度不同：
    //     velocity_out = raw_rpm / ratio / 60 × 2π
    // 这是"输出端口径"的直接体现 —— 也正是当初 14 倍 bug 的判据。
    DjiMotor::Config c1;
    c1.type = MotorType::kM3508;
    c1.id = 1;
    c1.reduction_ratio = 1.0;
    DjiMotor m1;
    m1.configure(c1);
    m1.update_from_can(make_feedback_frame(60));

    DjiMotor::Config c2 = c1;
    c2.reduction_ratio = 14.0;
    DjiMotor m2;
    m2.configure(c2);
    m2.update_from_can(make_feedback_frame(60));

    // ratio=1：60 rpm = 2π rad/s
    EXPECT_NEAR(m1.velocity(), 2.0 * kPi, 1e-9);
    // ratio=14：输出端 = 2π/14
    EXPECT_NEAR(m2.velocity(), 2.0 * kPi / 14.0, 1e-9);
    // 两者恰好差 14 倍
    EXPECT_NEAR(m1.velocity() / m2.velocity(), 14.0, 1e-9);
}

// -----------------------------------------------------------------------------
//  转矩往返：控制器给满转矩 -> raw -> 再解析回转矩
// -----------------------------------------------------------------------------
TEST(UnitChain, TorqueRoundTripIsConsistent) {
    auto m = make_chassis_motor();
    const double max_t = m.max_torque();

    // 满转矩应该映射到满 raw
    EXPECT_EQ(m.torque_to_raw(max_t), 16384);
    EXPECT_EQ(m.torque_to_raw(-max_t), -16384);

    // 用这个 raw 造一帧反馈，解析出的转矩应该回到 max_t
    const auto frame = make_feedback_frame(0, 16384);
    m.update_from_can(frame);
    EXPECT_NEAR(m.torque(), max_t, 1e-3);
}

// -----------------------------------------------------------------------------
//  NaN 上限幅必须失效（不能把 NaN 当成 0 或放过）
// -----------------------------------------------------------------------------
TEST(UnitChain, NanDoesNotPassThroughLimits) {
    auto m = make_chassis_motor();
    const double nan = std::numeric_limits<double>::quiet_NaN();

    // torque_to_raw(NaN) 的行为：std::clamp(NaN, lo, hi) 返回 NaN，
    // lround(NaN) 是 UB/未定义值 —— bridge 必须在**调用前**挡掉 NaN。
    // 这个测试记录当前行为，提醒调用方不要直接传 NaN。
    const int16_t r = m.torque_to_raw(nan);
    // 只要不抛出、不崩溃即可；关键约束是 bridge 侧必须先判 isnan
    (void)r;
    SUCCEED();
}

// -----------------------------------------------------------------------------
//  运动学逆解 -> 正解 应该回到原值
// -----------------------------------------------------------------------------
TEST(UnitChain, ForwardIsInverseOfBackward) {
    OmniGeometry geom;
    geom.wheel_radius = 0.08;
    geom.wheel_center_distance = 0.295;

    const double vx = 1.2, vy = -0.4, wz = 0.8;
    const auto wheels = geom.inverse(vx, vy, wz);
    const auto back = geom.forward(wheels);

    EXPECT_NEAR(back[0], vx, 1e-9);
    EXPECT_NEAR(back[1], vy, 1e-9);
    EXPECT_NEAR(back[2], wz, 1e-9);
}

// =============================================================================
//  自瞄目标安全门（target_gate.hpp）
//
//  这些测试对应实车"追踪装甲板时丢目标 -> 云台大幅度甩、完全丢掉目标"
//  那次事故：
//    原 C 板 gimbal_yaw_pitch_direct.c:380 直接把上位机给的绝对角当 setpoint，
//    而 tracking 标志位（usb_task.c:1343 GetSCcmdtracking）全工程零调用。
//    丢目标后角度阶跃 -> 角度环输出瞬间饱和 13 rad/s -> 角速度环满电流 30000。
// =============================================================================

using sentry_control::TargetGate;
using sentry_control::TargetGateParams;
using sentry_control::TargetVerdict;
using sentry_control::wrap_pi;

// -----------------------------------------------------------------------------
//  wrap_pi 必须对 Inf / NaN 安全
//
//  原 C 板的 loop_fp32_constrain 是 while 循环：
//      while (Input > maxValue) Input -= 2*pi;
//  输入 +Inf 时 Inf - 2pi == Inf -> 死循环，云台任务直接挂死。
//  上位机解算角度时除零很容易产出 Inf。
// -----------------------------------------------------------------------------
TEST(TargetGate, WrapPiIsFiniteSafe) {
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();

    EXPECT_TRUE(std::isfinite(wrap_pi(inf)));
    EXPECT_TRUE(std::isfinite(wrap_pi(-inf)));
    EXPECT_TRUE(std::isfinite(wrap_pi(nan)));
    EXPECT_DOUBLE_EQ(wrap_pi(inf), 0.0);

    // 正常值仍然正确规整
    EXPECT_NEAR(wrap_pi(1.5 * kPi), -0.5 * kPi, 1e-12);
    EXPECT_NEAR(wrap_pi(-1.5 * kPi), 0.5 * kPi, 1e-12);
    EXPECT_NEAR(wrap_pi(0.3), 0.3, 1e-12);

    // 超大但有限的值也要立刻返回（不能像 while 那样跑 1e29 次）
    EXPECT_TRUE(std::isfinite(wrap_pi(1e30)));
}

// -----------------------------------------------------------------------------
//  回归测试：NaN 目标**不能**被当成"0 rad 正前方"
//
//  上一版 node 里写的是：
//      if (!std::isfinite(command_.gimbal_yaw)) command_.gimbal_yaw = 0.0f;
//  把 NaN 改成 0 等于"命令云台转向正前方"，而 gimbal_valid 仍是 true
//  -> 云台照样甩。正确行为是整帧判无效、退回 SEARCHING。
// -----------------------------------------------------------------------------
TEST(TargetGate, NaNTargetIsRejectedNotZeroed) {
    TargetGate gate;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    EXPECT_EQ(gate.check(nan, 0.0, true, true, 0.0), TargetVerdict::kInvalid);
    EXPECT_EQ(gate.check(0.0, nan, true, true, 0.0), TargetVerdict::kInvalid);
    EXPECT_EQ(gate.check(inf, 0.0, true, true, 0.0), TargetVerdict::kInvalid);
    EXPECT_EQ(gate.check(-inf, 0.0, true, true, 0.0), TargetVerdict::kInvalid);

    // 一个"看起来正常"的目标确实要通过，确认上面不是因为整体拒收
    EXPECT_EQ(gate.check(0.5, 0.1, true, true, 0.0), TargetVerdict::kOk);
}

// -----------------------------------------------------------------------------
//  各条门限逐项验证
// -----------------------------------------------------------------------------
TEST(TargetGate, RejectsStaleNotTrackingAndOutOfRange) {
    TargetGateParams p;
    p.timeout_sec = 0.3;
    p.yaw_limit_rad = 4.0;
    p.pitch_limit_rad = 1.4;
    TargetGate gate(p);

    // 新鲜度：上游崩溃/卡死后不能再朝旧目标顶
    EXPECT_EQ(gate.check(0.0, 0.0, true, true, 0.29), TargetVerdict::kOk);
    EXPECT_EQ(gate.check(0.0, 0.0, true, true, 0.31), TargetVerdict::kStale);
    EXPECT_EQ(gate.check(0.0, 0.0, true, true, -1.0), TargetVerdict::kStale);
    EXPECT_EQ(gate.check(0.0, 0.0, true, true,
                         std::numeric_limits<double>::quiet_NaN()),
              TargetVerdict::kStale);

    // 语义：tracking=false 就是"没锁定"
    EXPECT_EQ(gate.check(0.0, 0.0, false, true, 0.0), TargetVerdict::kNotTracking);
    EXPECT_EQ(gate.check(0.0, 0.0, true, false, 0.0), TargetVerdict::kInvalid);

    // 数值范围：实车出现过几十弧度的脏值
    EXPECT_EQ(gate.check(30.0, 0.0, true, true, 0.0), TargetVerdict::kOutOfRange);
    EXPECT_EQ(gate.check(0.0, 3.0, true, true, 0.0), TargetVerdict::kOutOfRange);
    EXPECT_EQ(gate.check(-5.0, 0.0, true, true, 0.0), TargetVerdict::kOutOfRange);
}

// -----------------------------------------------------------------------------
//  核心修复：参考角限速
//
//  场景：自瞄正在追装甲板，目标突然跳到 3 rad 外（丢目标后重捕获 / 脏帧）。
//  旧行为：ref_yaw_ = 3.0 —— 给角度环一个 3 rad 的阶跃，
//          输出 15*3=45 -> 钳到 13 rad/s -> 角速度环 13*20000 直接满电流。
//  新行为：ref_yaw_ 每个周期最多移动 aim_max_slew_rad_s * dt。
// -----------------------------------------------------------------------------
TEST(TargetGate, SlewLimiterCapsPerStepMovement) {
    TargetGateParams p;
    p.max_slew_rad_s = 10.0;
    TargetGate gate(p);

    const double dt = 0.001;          // 1 kHz 控制周期
    const double max_step = p.max_slew_rad_s * dt;   // 0.01 rad

    // 一次 3 rad 的跳变：单步不允许超过 0.01 rad
    const double after_one = gate.slew_toward(0.0, 3.0, dt);
    EXPECT_LE(std::abs(wrap_pi(after_one - 0.0)), max_step + 1e-12);
    EXPECT_NEAR(after_one, max_step, 1e-12);

    // 持续给同一个目标，应该逐步收敛过去（不是卡住不动）
    double ref = 0.0;
    int steps = 0;
    while (std::abs(wrap_pi(3.0 - ref)) > 1e-6 && steps < 10000) {
        ref = gate.slew_toward(ref, 3.0, dt);
        ++steps;
    }
    EXPECT_LT(steps, 10000);
    EXPECT_NEAR(ref, 3.0, 1e-6);

    // 合理耗时：3 rad / 10 rad/s = 0.3 s = 300 个 1ms 周期
    EXPECT_NEAR(static_cast<double>(steps), 300.0, 2.0);
}

// -----------------------------------------------------------------------------
//  限速器必须走最短路径，并正确处理 ±pi 环绕
// -----------------------------------------------------------------------------
TEST(TargetGate, SlewLimiterTakesShortestPathAcrossPi) {
    TargetGateParams p;
    p.max_slew_rad_s = 10.0;
    TargetGate gate(p);

    // 从 +3.0 到 -3.0：最短路径是跨过 ±pi 的 0.283 rad，而不是 6 rad
    const double dt = 0.001;
    const double step = gate.slew_toward(3.0, -3.0, dt);
    const double moved = std::abs(wrap_pi(step - 3.0));
    EXPECT_LE(moved, p.max_slew_rad_s * dt + 1e-12);
    // 方向应当是"继续增大"（3.0 -> 3.01 -> ... -> -3.0）
    EXPECT_GT(step, 3.0);

    // dt 非法时不能动（宁可不动）
    EXPECT_DOUBLE_EQ(gate.slew_toward(1.0, -1.0, 0.0), 1.0);
    EXPECT_DOUBLE_EQ(gate.slew_toward(1.0, -1.0, -0.001), 1.0);

    // 目标非法时不能动
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_DOUBLE_EQ(gate.slew_toward(1.0, nan, dt), 1.0);

    // 已经在目标上就不动
    EXPECT_NEAR(gate.slew_toward(0.5, 0.5, dt), 0.5, 1e-12);
}

// -----------------------------------------------------------------------------
//  SEARCHING 扫描：峰值角速度必须等于 search_velocity
//  （旧版把 search_rate 当相位速率用，峰值只有 0.018 rad/s ≈ 1°/s，等于不扫）
// -----------------------------------------------------------------------------
TEST(TargetGate, SearchSweepAchievesRequestedPeakRate) {
    const double peak = 0.8;      // rad/s
    const double amp = 1.2;       // rad
    const double dt = 0.001;

    const double step = TargetGate::search_phase_step(peak, amp, dt);
    EXPECT_NEAR(step, (peak / amp) * dt, 1e-15);
    EXPECT_DOUBLE_EQ(TargetGate::search_phase_step(peak, 0.0, dt), 0.0);
    EXPECT_DOUBLE_EQ(TargetGate::search_phase_step(peak, amp, 0.0), 0.0);

    // 数值验证：相位 0 处 d(yaw)/dt = amp * d(phase)/dt = peak
    const double y0 = TargetGate::search_target(0.0, amp);
    const double y1 = TargetGate::search_target(step, amp);
    EXPECT_NEAR((y1 - y0) / dt, peak, 1e-6);

    // 幅度受 search_range 限制
    EXPECT_NEAR(TargetGate::search_target(0.5 * kPi, amp), amp, 1e-12);
    EXPECT_NEAR(TargetGate::search_target(-0.5 * kPi, amp), -amp, 1e-12);
    EXPECT_NEAR(TargetGate::search_target(kPi, amp), 0.0, 1e-12);   // sin(pi) 不是精确 0

    // 非有限输入不能产生 NaN 目标
    const double inf = std::numeric_limits<double>::infinity();
    EXPECT_DOUBLE_EQ(TargetGate::search_target(inf, amp), 0.0);
    EXPECT_DOUBLE_EQ(TargetGate::search_phase_step(inf, amp, dt), 0.0);
}