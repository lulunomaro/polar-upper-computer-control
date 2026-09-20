#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace sentry_referee {

// -----------------------------------------------------------------------------
//  RoboMaster 裁判系统串口协议
//
//  帧格式（一帧最多 128 字节）：
//    SOF(0xA5) | data_length(2, 小端) | seq(1) | CRC8(1) | CMD_ID(2) | data... | CRC16(2)
//
//    data_length 指的是 CMD_ID(2) + data + CRC16(2) 的长度
//    CRC8  校验前 4 字节（SOF..seq），初值 0xFF
//    CRC16 校验 SOF..data 全部（不含最后 2 字节），初值 0xFFFF
//
//  字段布局参考 StandardRobotpp/application/referee/protocol.h。
//  各赛季官方字段有微调，如果对不上，改这里的 offset 即可。
// -----------------------------------------------------------------------------
inline constexpr uint8_t kSof = 0xA5;
inline constexpr size_t kHeaderLen = 5;
inline constexpr size_t kMaxFrame = 128;

// 常用 CMD_ID
enum class CmdId : uint16_t {
    kGameStatus = 0x0001,
    kGameResult = 0x0002,
    kRobotHp = 0x0003,
    kRobotStatus = 0x0201,
    kPowerHeat = 0x0202,
    kShootData = 0x0207,            // 发射数据（弹速/射速）
    kProjectileAllowance = 0x0208,  // ⚠️ 允许发弹量是 0x0208，不是 0x0207
    kRfidStatus = 0x0209,
    kSentryInfo = 0x020D,
    kRobotInteraction = 0x0301,   // UI 绘制
};

// ---- CRC ----
uint8_t crc8(const uint8_t* data, size_t len, uint8_t init = 0xFF);
uint16_t crc16(const uint8_t* data, size_t len, uint16_t init = 0xFFFF);

// 校验一整帧（含 CRC8 和 CRC16）
bool verify_frame(const uint8_t* frame, size_t len);

// -----------------------------------------------------------------------------
//  解析结果
// -----------------------------------------------------------------------------
struct Status {
    bool online = false;
    uint8_t robot_id = 0;
    uint8_t robot_level = 0;
    uint16_t hp = 0, max_hp = 0;

    uint16_t heat = 0, heat_limit = 0;
    uint16_t projectile_allowance = 0;

    uint8_t game_progress = 0;
    uint16_t stage_remain_time = 0;

    float chassis_power = 0.0f;
    float chassis_power_limit = 0.0f;
    float buffer_energy = 0.0f;

    uint8_t team_color = 0;   // 0 红 1 蓝
};

// -----------------------------------------------------------------------------
//  流式解帧器：把 UART 收到的碎片字节喂进来，产出完整帧
// -----------------------------------------------------------------------------
class FrameParser {
public:
    struct Frame {
        CmdId cmd_id;
        std::span<const uint8_t> data;   // 指向内部缓冲，回调返回前有效
    };

    template <typename Fn>
    void push(const uint8_t* bytes, size_t len, Fn&& on_frame) {
        for (size_t i = 0; i < len; ++i)
            push_byte(bytes[i], on_frame);
    }

    template <typename Fn>
    void push_byte(uint8_t b, Fn&& on_frame) {
        // 找帧头
        if (fill_ == 0) {
            if (b != kSof)
                return;
            buf_[0] = b;
            fill_ = 1;
            return;
        }

        buf_[fill_++] = b;

        if (fill_ == kHeaderLen) {
            const uint16_t data_len =
                static_cast<uint16_t>(buf_[1] | (buf_[2] << 8));
            expected_ = kHeaderLen + data_len;
            if (expected_ > kMaxFrame) {
                reset_();
                return;
            }
        }

        if (fill_ >= kHeaderLen && fill_ == expected_) {
            if (!verify_frame(buf_, fill_)) {
                // 校验失败：从第二个字节重新找帧头
                shift_();
                return;
            }
            const auto cmd = static_cast<CmdId>(
                static_cast<uint16_t>(buf_[5] | (buf_[6] << 8)));
            Frame f;
            f.cmd_id = cmd;
            // data = CMD_ID 之后、CRC16 之前
            f.data = std::span<const uint8_t>(buf_ + 7, fill_ - 7 - 2);
            on_frame(f);
            reset_();
        }
    }

private:
    void reset_() {
        fill_ = 0;
        expected_ = 0;
    }
    void shift_() {
        // 丢掉第一个字节，把剩下的往前挪，重新同步
        for (size_t i = 1; i < fill_; ++i)
            buf_[i - 1] = buf_[i];
        --fill_;
        expected_ = 0;
        // 重新判断长度
        if (fill_ == 0)
            return;
        if (buf_[0] != kSof) {
            reset_();
            return;
        }
    }

    uint8_t buf_[kMaxFrame]{};
    size_t fill_ = 0;
    size_t expected_ = 0;
};

}  // namespace sentry_referee