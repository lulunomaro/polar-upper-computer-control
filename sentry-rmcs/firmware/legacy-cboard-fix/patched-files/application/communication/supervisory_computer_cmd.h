/**
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  * @file       usb.c/h
  * @brief      
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Nov-25-2024     Penguin         1. done
  *  V1.1.0     2026-4-8        CJH             1. done
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  */

#ifndef USB_H
#define USB_H

#include "stdbool.h"
#include "struct_typedef.h"

//API

extern inline uint8_t GetUsbStatus(void);
extern inline float GetScCmdChassisSpeed(uint8_t axis);
extern inline float GetScCmdChassisVelocity(uint8_t axis);
extern inline float GetScCmdChassisAngle(uint8_t axis);
extern inline float GetScCmdChassisHeight(void);
extern inline float GetScCmdGimbalAngle(uint8_t axis);
extern inline uint8_t GetScCmdFire(void);
extern inline uint8_t GetScCmdFricOn(void);
extern inline float GetVirtualRcCh(uint8_t channel);
extern inline char GetVirtualRcSw(uint8_t channel);
//自瞄是否锁定目标。官方新版用它切换 SEARCHING/TRACKING，本 fork 漏了声明。
extern inline bool GetSCcmdtracking(void);
//上位机云台角度指令是否可信（掉线 / NaN / Inf / 越界都为 false）。
extern inline bool GetScCmdGimbalValid(void);

#endif  // USB_H
/*------------------------------ End of File ------------------------------*/
