#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <span>

#include <sentry_bridge/can_ids.hpp>

namespace sentry_bridge {

// -----------------------------------------------------------------------------
// DJI 电机模型
//
// 职责：把"输出端物理量"和"CAN 原始值"互相换算。
// 上层控制器只跟 angle[rad] / velocity[rad/s] / torque[N·m] 打交道，
// 电机的转矩常数、减速比、编码器零点都封在这里。
//
// 参数来自 StandardRobotpp 的 robot_param_sentineil.h：
//   底盘   M3508  减速比 14
//   云台   GM6020 减速比 1
//   摩擦轮 M3508  减速比 1
//   拨弹盘 M2006  减速比 1（TRIGGER_REDUCTION_RATIO）
// -----------------------------------------------------------------------------
enum class MotorType : uint8_t {
    kM2006 = 0,
    kM3508 = 1,
    kGM6020 = 2,
};

// 原始指令满量程。
//   M2006  : motor.h DJI_GM2006_MAX_CURRENT   = 10000
//   M3508  : motor.h DJI_GM3508_MAX_CURRENT   = 16384
//   GM6020 : motor.h DJI_GM6020_MAX_VOLTAGE   = 30000   ← 是"电压"，不是电流
//            （GM6020 走 0x1FF 电压帧；C 的云台 PID max_out 也是 30000）
inline constexpr std::array<int16_t, 3> kRawCurrentMax{10000, 16384, 30000};

inline constexpr std::array<double, 3> kCurrentMax{10.0, 20.0, 3.0};

// 电机端转矩常数 (N·m/A)
inline constexpr std::array<double, 3> kTorqueConstant{
    0.18 * 1.0 / 36.0,           // M2006
    0.3 * 187.0 / 3591.0,        // M3508
    0.741,                       // GM6020
};

class DjiMotor {
public:
    struct Config {
        MotorType type = MotorType::kM3508;
        uint8_t id = 1;
        double reduction_ratio = 1.0;
        bool reversed = false;
        int encoder_zero_point = 0;
        bool multi_turn = false;
    };

    DjiMotor() = default;

    void configure(const Config& cfg) {
        cfg_ = cfg;

        // ⚠️ 防御：减速比必须是**正的有限值**。
        //    一旦传进 0 / 负数 / NaN，下面所有换算系数会变成 inf 或 NaN：
        //      - 反馈 angle/velocity/torque 全变 NaN（下游看到"轴失灵"）
        //      - 命令端 torque_to_raw() 算出 inf/NaN 电流（比失灵更危险）
        //    布局表里改错一个数字就会踩到，所以这里直接钳成 1.0（= 不做折算）。
        if (!std::isfinite(cfg_.reduction_ratio) || cfg_.reduction_ratio <= 0.0)
            cfg_.reduction_ratio = 1.0;

        sign_ = cfg_.reversed ? -1.0 : 1.0;

        // ⚠️ 单位口径：**输出端 SI**（和 RMCS 一致）。
        //
        //   angle    [rad]      输出端角度
        //   velocity [rad/s]    输出端角速度
        //   torque   [N·m]      输出端转矩
        //
        // 即：raw 值一律**除以 reduction_ratio**（角度/速度），转矩**乘** reduction_ratio。
        // reversal（sign）一致地作用于三者。
        //
        // 为什么用输出端而不是原 C 的转子侧：
        //   1. RMCS 就是这么做的（rmcs_core/.../device/dji_motor.hpp）
        //   2. 控制器只跟物理量打交道，减速比不出设备层
        //   3. 运动学（omni.hpp）天然输出端（v/R），不需要再乘 ratio
        //
        // ⚠️ 三条必须同时成立，否则就是当初那个 14 倍错误：
        //     DjiMotor 反馈 = 输出端
        //     omni.hpp 设定 = 输出端
        //     yaml 增益按 ratio² 换算
        //
        // 编码器 0..8191 -> 输出端弧度
        double const kRawFull = 8192.0;
        raw_angle_to_angle_ = sign_ / cfg.reduction_ratio / kRawFull * 2.0 * std::numbers::pi;
        angle_to_raw_angle_ = 1.0 / raw_angle_to_angle_;

        // 转速 rpm -> 输出端 rad/s
        raw_rpm_to_velocity_ = sign_ / cfg.reduction_ratio / 60.0 * 2.0 * std::numbers::pi;
        velocity_to_raw_rpm_ = 1.0 / raw_rpm_to_velocity_;

        // 原始电流 -> 输出端转矩
        const size_t idx = static_cast<size_t>(cfg.type);
        raw_current_to_torque_ =
            sign_ * cfg.reduction_ratio * kTorqueConstant[idx] / kRawCurrentMax[idx] * kCurrentMax[idx];
        torque_to_raw_current_ = 1.0 / raw_current_to_torque_;

        max_torque_ = cfg.reduction_ratio * kTorqueConstant[idx] * kCurrentMax[idx];
        initialized_ = true;
    }

    [[nodiscard]] bool initialized() const { return initialized_; }
    [[nodiscard]] uint8_t id() const { return cfg_.id; }
    [[nodiscard]] MotorType type() const { return cfg_.type; }
    [[nodiscard]] double max_torque() const { return max_torque_; }

    // 下面三个只读访问器只为"启动时打印布局 / 自检"用：
    // reversed / ratio 写错是实车上最常见的两类事故（轴反向、14 倍口径错），
    // 打到日志里就不用再靠猜。
    [[nodiscard]] bool reversed() const { return sign_ < 0.0; }
    [[nodiscard]] double ratio() const { return cfg_.reduction_ratio; }
    [[nodiscard]] bool multi_turn() const { return cfg_.multi_turn; }

    // ---- CAN 帧 -> 物理量 -------------------------------------------------
    void update_from_can(std::span<const std::byte, 8> data) {
        // 没 configure() 过的电机（系数全是 0）不能解析反馈：
        // 否则 angle 会算成 -π 这种"看起来合理"的假值，并且 valid_ 会被置 true，
        // 下游就会在一路根本不存在的电机上闭环。
        if (!initialized_) [[unlikely]]
            return;

        raw_ecd_ = read_u16(data, 0);
        raw_rpm_ = static_cast<int16_t>(read_u16(data, 2));
        raw_current_ = static_cast<int16_t>(read_u16(data, 4));
        temperature_ = static_cast<uint8_t>(std::to_integer<uint8_t>(data[6]));

        // 编码器零点 + 多圈累积
        int32_t ecd = static_cast<int32_t>(raw_ecd_) - cfg_.encoder_zero_point;
        ecd %= 8192;
        if (ecd < 0)
            ecd += 8192;

        if (cfg_.multi_turn) {
            // ⚠️ 第一帧必须只做基准，不能拿默认的 last_ecd_ = 0 去算 delta。
            //    否则首帧 delta 就是 ecd 本身（最多 ±4096 计数），multi_turn_count_
            //    带着这个假偏移跑下去 —— 表现是"上电瞬间整轴角度跳一下"，
            //    对有角度环的轴（底盘跟随/拨弹角度环）就是一次真实的位置冲击。
            if (!have_last_ecd_) {
                last_ecd_ = ecd;
                multi_turn_count_ = 0;
                have_last_ecd_ = true;
            } else {
                int32_t delta = ecd - last_ecd_;
                if (delta > 4096)
                    delta -= 8192;
                else if (delta < -4096)
                    delta += 8192;
                multi_turn_count_ += delta;
                last_ecd_ = ecd;
            }
            angle_ = static_cast<double>(multi_turn_count_) * raw_angle_to_angle_;
        } else {
            // 单圈角，和 C 的 `ecd * 2π / 8192 - π` 同口径（范围 [-π, π]）
            //
            // ⚠️ 云台两个轴**必须**保持单圈语义，不要在这里改成 multi_turn：
            //    实车 pitch 的机械行程（ecd 170..6696）会跨过 8192/0 这个 wrap 点
            //    （最高点 +1.994 rad、最低点 -3.011 rad，差 1.278 rad 才是真行程）。
            //    控制器靠 wrap_pi(angle - mid) 处理这个跳变并把 raw_ecd 一起发出去，
            //    这里改成连续角会和它的解算口径打架。
            angle_ = static_cast<double>(ecd) * raw_angle_to_angle_
                   - sign_ * std::numbers::pi;
            last_ecd_ = ecd;
            have_last_ecd_ = true;
        }

        velocity_ = static_cast<double>(raw_rpm_) * raw_rpm_to_velocity_;
        torque_ = static_cast<double>(raw_current_) * raw_current_to_torque_;
        valid_ = true;
    }

    // ---- 反馈 CAN ID --------------------------------------------------------
    // 原 StandardRobotpp 的做法（application/robot_cmd/CAN_receive.c:468-481）：
    //   M2006 / M3508 : 反馈 ID = 0x200 + id
    //   GM6020        : 反馈 ID = 0x204 + id   （原代码是 get(id + 3)，等价）
    //
    // 这两个区间在 0x205..0x208 上重叠，所以**必须按电机类型判别**，
    // 不能按 CAN ID 落在哪个区间来猜类型。
    [[nodiscard]] uint32_t feedback_can_id() const {
        const uint32_t base =
            (cfg_.type == MotorType::kGM6020) ? 0x204u : 0x200u;
        return base + cfg_.id;
    }

    // ---- 电流/电压控制帧归属 ------------------------------------------------
    // M3508 / M2006 用电流帧：id 1-4 走 0x200，5-8 走 0x1FF
    // GM6020        用电压帧：id 1-4 走 0x1FF，5-7 走 0x2FF
    [[nodiscard]] uint32_t control_can_id() const {
        if (cfg_.type == MotorType::kGM6020)
            return (cfg_.id <= 4) ? 0x1FFu : 0x2FFu;
        return (cfg_.id <= 4) ? 0x200u : 0x1FFu;
    }
    // 在一帧 4 槽里的位置（0..3），不在范围内返回 -1
    [[nodiscard]] int control_slot() const {
        const int id = static_cast<int>(cfg_.id);
        if (cfg_.type == MotorType::kGM6020)
            return (id >= 1 && id <= 4) ? id - 1 : (id >= 5 && id <= 7 ? id - 5 : -1);
        return (id >= 1 && id <= 4) ? id - 1 : (id >= 5 && id <= 8 ? id - 5 : -1);
    }

    // ---- 原始电流限幅（上层直接给 CAN 电流值时用）---------------------------
    [[nodiscard]] int16_t clamp_raw_current(int16_t raw) const {
        const auto idx = static_cast<size_t>(cfg_.type);
        const int16_t lim = kRawCurrentMax[idx];
        return std::clamp(raw, static_cast<int16_t>(-lim), lim);
    }

    // ---- 物理量 -> CAN 原始电流 -------------------------------------------
    [[nodiscard]] int16_t torque_to_raw(double torque) const {
        // ⚠️ 必须先挡非有限值，**不能**指望下面的 std::clamp：
        //    - NaN：clamp 内部全是 false 比较 → 原样放行 → std::lround(NaN)
        //           是未定义行为（可能返回任意 int16 = 任意电流）
        //    - ±Inf：会被 clamp 钳到满量程 → 满转矩输出，而不是"不要动"
        //    按 RMCS 约定统一处理：非有限值 = 无效 = 0。
        if (!std::isfinite(torque)) [[unlikely]]
            return 0;

        double raw = torque * torque_to_raw_current_;
        const auto idx = static_cast<size_t>(cfg_.type);
        raw = std::clamp(raw, -static_cast<double>(kRawCurrentMax[idx]),
                         static_cast<double>(kRawCurrentMax[idx]));
        return static_cast<int16_t>(std::lround(raw));
    }

    [[nodiscard]] double angle() const { return angle_; }
    [[nodiscard]] double velocity() const { return velocity_; }
    [[nodiscard]] double torque() const { return torque_; }
    [[nodiscard]] uint8_t temperature() const { return temperature_; }
    [[nodiscard]] uint16_t raw_ecd() const { return raw_ecd_; }
    [[nodiscard]] int16_t raw_rpm() const { return raw_rpm_; }
    [[nodiscard]] int16_t raw_current() const { return raw_current_; }
    [[nodiscard]] bool valid() const { return valid_; }

private:
    // ⚠️ DJI 电机 CAN 反馈使用大端：CAN_receive.c:97-99
    //     ecd   = rx[0] << 8 | rx[1]
    //     rpm   = rx[2] << 8 | rx[3]
    //     current = rx[4] << 8 | rx[5]
    static uint16_t read_u16(std::span<const std::byte, 8> d, size_t off) {
        return (static_cast<uint16_t>(std::to_integer<uint8_t>(d[off])) << 8)
             | static_cast<uint16_t>(std::to_integer<uint8_t>(d[off + 1]));
    }

    Config cfg_{};
    double sign_ = 1.0;
    double raw_angle_to_angle_ = 0.0;
    double angle_to_raw_angle_ = 0.0;
    double raw_rpm_to_velocity_ = 0.0;
    double velocity_to_raw_rpm_ = 0.0;
    double raw_current_to_torque_ = 0.0;
    double torque_to_raw_current_ = 0.0;
    double max_torque_ = 0.0;

    int32_t last_ecd_ = 0;
    int32_t multi_turn_count_ = 0;
    bool have_last_ecd_ = false;   // 多圈累积的基准是否已经建立（见 update_from_can）

    double angle_ = 0.0;
    double velocity_ = 0.0;
    double torque_ = 0.0;
    uint16_t raw_ecd_ = 0;
    int16_t raw_rpm_ = 0;
    int16_t raw_current_ = 0;
    uint8_t temperature_ = 0;

    bool initialized_ = false;
    bool valid_ = false;
};

// -----------------------------------------------------------------------------
// 把 4 个 int16 打包成 8 字节 CAN 数据（**大端**：每 2 字节先高字节，
// 和 StandardRobotpp 一致）
//
// ⚠️ 这里以前把注释写成"小端"，把后来的人（包括当初移植的人）带偏过一次 ——
//    实现和原车固件都是**大端**，别再改：
//      CAN_cmd_dji.c  MultipleMotorControl(): tx_data[0]=value>>8, tx_data[1]=value
//      CAN_receive.c  DjiFdbData():           ecd = rx[0]<<8 | rx[1]
//    字节序代码（下面 out[i*2] 放高字节）是**对的**，不要动。
// -----------------------------------------------------------------------------
inline std::array<std::byte, 8> pack_int16x4(
    int16_t a, int16_t b, int16_t c, int16_t d) {
    std::array<std::byte, 8> out{};
    const int16_t v[4]{a, b, c, d};
    for (size_t i = 0; i < 4; ++i) {
        const uint16_t u = static_cast<uint16_t>(v[i]);
        // 原 C CAN_cmd_dji.c:96-102 也是大端：先高字节。
        out[i * 2] = static_cast<std::byte>((u >> 8) & 0xFF);
        out[i * 2 + 1] = static_cast<std::byte>(u & 0xFF);
    }
    return out;
}

}  // namespace sentry_bridge