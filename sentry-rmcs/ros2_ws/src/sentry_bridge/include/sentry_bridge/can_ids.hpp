#pragma once

#include <cstdint>

namespace sentry_bridge::can {

// -----------------------------------------------------------------------------
// DJI 电机 CAN 帧 ID
//
// 控制帧（上位机 -> 电机）
//   0x200  电机 ID 1..4  （M3508 / M2006 电流控制，4 个 int16 打包）
//   0x1FF  电机 ID 5..8  （同上）
//   0x1FF  GM6020 ID 1..4（电压控制）
//   0x2FF  GM6020 ID 5..7
//
// 反馈帧（电机 -> 上位机）
//   M3508 / M2006 : 0x200 + id   (0x201 .. 0x208)
//   GM6020        : 0x204 + id   (0x205 .. 0x20B)
// -----------------------------------------------------------------------------
inline constexpr uint32_t kControlFrame1To4 = 0x200;
inline constexpr uint32_t kControlFrame5To8 = 0x1FF;
inline constexpr uint32_t kVoltageFrame1To4 = 0x1FF;
inline constexpr uint32_t kVoltageFrame5To7 = 0x2FF;

inline constexpr uint32_t kFeedbackBaseCurrent = 0x200;  // M3508 / M2006
inline constexpr uint32_t kFeedbackBaseVoltage = 0x204;  // GM6020

// -----------------------------------------------------------------------------
// 裁判系统串口（走 librmcs 的 UART1，即 C 板 USART1）
// 波特率 115200，8N1
// -----------------------------------------------------------------------------
inline constexpr uint32_t kRefereeBaudrate = 115200;

// -----------------------------------------------------------------------------
// 云台两个 GM6020 共用 0x1FF 电压帧，所以它们必须在同一条 CAN 上
// -----------------------------------------------------------------------------
inline constexpr uint8_t kGimbalYawId = 1;
inline constexpr uint8_t kGimbalPitchId = 2;

}  // namespace sentry_bridge::can