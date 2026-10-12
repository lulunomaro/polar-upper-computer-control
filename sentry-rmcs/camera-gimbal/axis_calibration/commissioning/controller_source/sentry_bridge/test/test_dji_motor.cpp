// =============================================================================
//  sentry_bridge 单元测试
//
//  重点锁死两个曾经真实出过问题的点：
//   1) GM6020 与 M3508 的反馈 CAN ID 区间重叠（0x205..0x208），
//      必须按电机类型判别，否则云台反馈会被吞掉 → 云台满输出顶限位
//   2) 控制帧 ID / 槽位映射，id 5..8 不能丢
// =============================================================================
#include <gtest/gtest.h>

#include <sentry_bridge/dji_motor.hpp>

using sentry_bridge::DjiMotor;
using sentry_bridge::MotorType;

namespace {

DjiMotor make(MotorType t, uint8_t id) {
    DjiMotor::Config c;
    c.type = t;
    c.id = id;
    c.reduction_ratio = 1.0;
    DjiMotor m;
    m.configure(c);
    return m;
}

}  // namespace

// -----------------------------------------------------------------------------
//  反馈 CAN ID
// -----------------------------------------------------------------------------
TEST(DjiMotorFeedbackId, M3508AndM2006Use0x200Base) {
    EXPECT_EQ(make(MotorType::kM3508, 1).feedback_can_id(), 0x201u);
    EXPECT_EQ(make(MotorType::kM3508, 4).feedback_can_id(), 0x204u);
    EXPECT_EQ(make(MotorType::kM3508, 8).feedback_can_id(), 0x208u);
    EXPECT_EQ(make(MotorType::kM2006, 3).feedback_can_id(), 0x203u);
}

TEST(DjiMotorFeedbackId, GM6020Uses0x204Base) {
    EXPECT_EQ(make(MotorType::kGM6020, 1).feedback_can_id(), 0x205u);
    EXPECT_EQ(make(MotorType::kGM6020, 2).feedback_can_id(), 0x206u);
    EXPECT_EQ(make(MotorType::kGM6020, 7).feedback_can_id(), 0x20Bu);
}

// 这是当初出 P0 bug 的核心场景：
// 哨兵 CAN2 上 GM6020 yaw=id1 的反馈 ID 是 0x205，
// 而 M3508 id5 的反馈 ID 也是 0x205 —— 两者在同一区间。
// 靠"ID 落在 0x201..0x208 就是 M3508"会误判。
TEST(DjiMotorFeedbackId, GM6020AndM3508IdsCollide) {
    const auto gm = make(MotorType::kGM6020, 1);
    const auto m3 = make(MotorType::kM3508, 5);
    EXPECT_EQ(gm.feedback_can_id(), m3.feedback_can_id());   // 都是 0x205
    // 所以判别**必须**用类型，不能只靠 ID 区间 —— 这里用类型区分
    EXPECT_NE(gm.type(), m3.type());
}

// -----------------------------------------------------------------------------
//  控制帧 ID 与槽位
// -----------------------------------------------------------------------------
TEST(DjiMotorControlFrame, CurrentFrameGroups) {
    // M3508/M2006：id 1-4 走 0x200，5-8 走 0x1FF
    EXPECT_EQ(make(MotorType::kM3508, 1).control_can_id(), 0x200u);
    EXPECT_EQ(make(MotorType::kM3508, 4).control_can_id(), 0x200u);
    EXPECT_EQ(make(MotorType::kM3508, 5).control_can_id(), 0x1FFu);
    EXPECT_EQ(make(MotorType::kM2006, 8).control_can_id(), 0x1FFu);
}

TEST(DjiMotorControlFrame, VoltageFrameGroupsForGM6020) {
    // GM6020：id 1-4 走 0x1FF，5-7 走 0x2FF
    EXPECT_EQ(make(MotorType::kGM6020, 1).control_can_id(), 0x1FFu);
    EXPECT_EQ(make(MotorType::kGM6020, 4).control_can_id(), 0x1FFu);
    EXPECT_EQ(make(MotorType::kGM6020, 5).control_can_id(), 0x2FFu);
    EXPECT_EQ(make(MotorType::kGM6020, 7).control_can_id(), 0x2FFu);
}

TEST(DjiMotorControlFrame, SlotsCoverId5to8) {
    // id 5..8 必须有槽位，不能被丢掉（哨兵之外很多车型的摩擦轮/拨弹在这里）
    EXPECT_EQ(make(MotorType::kM3508, 5).control_slot(), 0);
    EXPECT_EQ(make(MotorType::kM3508, 6).control_slot(), 1);
    EXPECT_EQ(make(MotorType::kM3508, 7).control_slot(), 2);
    EXPECT_EQ(make(MotorType::kM3508, 8).control_slot(), 3);

    EXPECT_EQ(make(MotorType::kGM6020, 5).control_slot(), 0);
    EXPECT_EQ(make(MotorType::kGM6020, 7).control_slot(), 2);
}

TEST(DjiMotorControlFrame, RejectsOutOfRangeIds) {
    EXPECT_EQ(make(MotorType::kM3508, 0).control_slot(), -1);
    EXPECT_EQ(make(MotorType::kM3508, 9).control_slot(), -1);
    EXPECT_EQ(make(MotorType::kGM6020, 8).control_slot(), -1);
}

// -----------------------------------------------------------------------------
//  反馈解析
// -----------------------------------------------------------------------------
TEST(DjiMotorParse, DecodesRpmAsOutputShaft) {
    // ⚠️ 口径是**输出端**（和 RMCS 一致）：raw 值要**除以** reduction_ratio。
    //
    //   这是当初出过 14 倍 bug 的地方 —— 曾经这里断言"不除减速比"，
    //   于是测试把 bug 锁死了。现在断言的是正确行为。
    DjiMotor::Config c;
    c.type = MotorType::kM3508;
    c.id = 1;
    c.reduction_ratio = 14.0;   // 底盘轮
    DjiMotor m;
    m.configure(c);

    std::array<std::byte, 8> d{};
    d[2] = std::byte{0};       // raw_rpm = 60（大端：0x00,0x3C）
    d[3] = std::byte{60};
    d[4] = std::byte{0x03};    // raw_current = 1000（大端：0x03,0xE8）
    d[5] = std::byte{0xE8};
    m.update_from_can(d);

    // 转子 60 rpm = 2π rad/s  →  输出端 = 2π / 14
    EXPECT_NEAR(m.velocity(), 2.0 * 3.14159265358979323846 / 14.0, 1e-9);
}

TEST(DjiMotorByteOrder, BigEndianWireFormatMatchesOriginalCBoard) {
    auto m = make(MotorType::kM3508, 1);
    std::array<std::byte, 8> d{};
    d[0] = std::byte{0x12};    // ecd = 0x1234
    d[1] = std::byte{0x34};
    d[2] = std::byte{0x00};    // rpm = 60
    d[3] = std::byte{0x3C};
    d[4] = std::byte{0x03};    // current = 1000
    d[5] = std::byte{0xE8};
    m.update_from_can(d);
    EXPECT_EQ(m.raw_ecd(), 0x1234u);
    EXPECT_EQ(m.raw_rpm(), 60);
    EXPECT_EQ(m.raw_current(), 1000);

    const auto tx = sentry_bridge::pack_int16x4(0x1234, -2, 0, 0);
    EXPECT_EQ(std::to_integer<uint8_t>(tx[0]), 0x12);
    EXPECT_EQ(std::to_integer<uint8_t>(tx[1]), 0x34);
    EXPECT_EQ(std::to_integer<uint8_t>(tx[2]), 0xFF);
    EXPECT_EQ(std::to_integer<uint8_t>(tx[3]), 0xFE);
}

TEST(DjiMotorParse, ClampsRawCurrentPerType) {
    auto m = make(MotorType::kM3508, 1);
    EXPECT_EQ(m.clamp_raw_current(30000), 16384);
    EXPECT_EQ(m.clamp_raw_current(-30000), -16384);

    auto m2 = make(MotorType::kM2006, 1);
    EXPECT_EQ(m2.clamp_raw_current(30000), 10000);

    // GM6020 是电压控制（0x1FF），满量程对齐 C 的 DJI_GM6020_MAX_VOLTAGE = 30000
    // ⚠️ 注意 int16_t 的范围是 ±32767：传 40000 会溢出回绕成 -25536。
    //    这里用 32000（超过 30000 的限幅、但装得进 int16_t）。
    auto m3 = make(MotorType::kGM6020, 1);
    EXPECT_EQ(m3.clamp_raw_current(32000), 30000);
    EXPECT_EQ(m3.clamp_raw_current(-32000), -30000);
}

// -----------------------------------------------------------------------------
//  转矩 ↔ 原始电流（输出端口径）
//
//  对齐 RMCS 的 DjiMotor：
//    torque = sign * ratio * τ_const / i_raw_max * i_rated * raw_current
//  控制器只说转矩 (N·m)，raw 只在设备层出现。
// -----------------------------------------------------------------------------
namespace {
double torque_per_raw(MotorType t, double ratio) {
    DjiMotor::Config c;
    c.type = t;
    c.id = 1;
    c.reduction_ratio = ratio;
    DjiMotor m;
    m.configure(c);
    // 用满量程回推系数：torque_to_raw(max_torque) 应该是满 raw
    return m.max_torque() / [&] {
        switch (t) {
        case MotorType::kM2006: return 10000.0;
        case MotorType::kM3508: return 16384.0;
        case MotorType::kGM6020: return 25000.0;
        }
        return 1.0;
    }();
}
}  // namespace

TEST(DjiMotorTorque, MaxTorqueMatchesMotorSpec) {
    // 注意 make() 辅助函数固定用 ratio=1，所以要测底盘轮必须单独构造。
    auto with_ratio = [](MotorType t, double ratio) {
        DjiMotor::Config c;
        c.type = t;
        c.id = 1;
        c.reduction_ratio = ratio;
        DjiMotor m;
        m.configure(c);
        return m;
    };

    // M3508 @14:1 -> 14 * (0.3*187/3591) * 20 = 4.374 N·m
    EXPECT_NEAR(with_ratio(MotorType::kM3508, 14.0).max_torque(), 4.374, 1e-2);
    // M3508 @1:1 -> 0.3124 N·m
    EXPECT_NEAR(with_ratio(MotorType::kM3508, 1.0).max_torque(), 0.31245, 1e-3);
    // M2006 @1:1 -> 0.005 * 10 = 0.05 N·m
    EXPECT_NEAR(with_ratio(MotorType::kM2006, 1.0).max_torque(), 0.05, 1e-4);
    // GM6020 -> 0.741 * 3 = 2.223 N·m
    EXPECT_NEAR(with_ratio(MotorType::kGM6020, 1.0).max_torque(), 2.223, 1e-3);
}

TEST(DjiMotorTorque, FullTorqueMapsToFullRawCurrent) {
    DjiMotor::Config c;
    c.type = MotorType::kM3508;
    c.id = 1;
    c.reduction_ratio = 14.0;
    DjiMotor m;
    m.configure(c);

    EXPECT_EQ(m.torque_to_raw(m.max_torque()), 16384);
    EXPECT_EQ(m.torque_to_raw(-m.max_torque()), -16384);
    EXPECT_EQ(m.torque_to_raw(0.0), 0);

    // 超过最大转矩要限幅，不能溢出
    EXPECT_EQ(m.torque_to_raw(100.0), 16384);
    EXPECT_EQ(m.torque_to_raw(-100.0), -16384);
}

TEST(DjiMotorTorque, HalfTorqueIsAboutHalfCurrent) {
    DjiMotor::Config c;
    c.type = MotorType::kM2006;
    c.id = 1;
    c.reduction_ratio = 1.0;
    DjiMotor m;
    m.configure(c);

    const int16_t half = m.torque_to_raw(m.max_torque() * 0.5);
    EXPECT_NEAR(half, 5000, 2);   // M2006 raw 满量程 10000
}

TEST(DjiMotorTorque, ReversedFlipsBothFeedbackAndCommand) {
    DjiMotor::Config c;
    c.type = MotorType::kM3508;
    c.id = 1;
    c.reduction_ratio = 1.0;
    c.reversed = true;
    DjiMotor m;
    m.configure(c);

    // 反向电机的转矩系数取反 → 同样转矩给出相反 raw
    DjiMotor::Config cf;
    cf.type = MotorType::kM3508;
    cf.id = 1;
    cf.reduction_ratio = 1.0;
    cf.reversed = false;
    DjiMotor mf;
    mf.configure(cf);

    EXPECT_EQ(m.torque_to_raw(0.1), -mf.torque_to_raw(0.1));
}