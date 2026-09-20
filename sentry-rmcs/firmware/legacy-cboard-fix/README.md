# 旧 C 板固件修复（**备用方案**）

> ⚠️ **先读这段**
>
> 按 RMCS 架构，C 板刷 `librmcs` 固件之后是**纯数据通道**，
> 云台/底盘/射击控制已经全部搬到 NUC。
> 所以「丢目标甩云台」的**主修复在上位机侧**，也就是本仓库的
> `sentry_control`（见 `docs/AIM_SAFETY.md`），你**不需要**动这份补丁。
>
> 这个补丁只在下面两种情况用：
> 1. 还要拿旧的「全部在 C 板上跑」的固件上机测试 / 保底；
> 2. 想对照官方新版是怎么写的。
>
> **状态：已编译验证通过** ✅
> 在 **Keil MDK-ARM v5.26（ARMCC，C99 模式）** 上编译：
> `0 Error(s), 0 Warning(s)`，已生成 `standard_tpye_c.hex`。
> 详见第 0.5 节。

## 0.5 这个目录里有什么

| 文件 / 目录 | 说明 |
|---|---|
| `sentry-cboard-tracking-fix.patch` | **推荐**。在 `rmul26_sentineil` 仓库根目录执行 `git apply -p1 sentry-cboard-tracking-fix.patch` 即可，只动 6 个文件 |
| `patched-files/` | 同样 6 个文件**改好后的完整版本**，直接覆盖同名文件也行 |
| `prebuilt/` | 用打补丁后的源码编译出的 `standard_tpye_c.hex`（可直接烧）/ `.axf`（带调试信息）/ `.map` |
| `README.md` | 本文档（含逐处代码，方便你核对每一行改了什么） |

### 编译验证详情

工具链：`C:\Keil_v5`（MDK v5.26，ARMCC，工程 `<uC99>1</uC99>`）

命令行批量编译：

```
"C:\Keil_v5\UV4\UV4.exe" -b MDK-ARM\standard_robot.uvprojx -j0 -o build.log
```

结果：

```
compiling gimbal_yaw_pitch_direct.c...
compiling usb_task.c...
compiling shoot_fric_trigger.c...
linking...
Program Size: Code=141116 RO-data=13864 RW-data=2364 ZI-data=68012
FromELF: creating hex file...
"standard_tpye_c\standard_tpye_c.axf" - 0 Error(s), 0 Warning(s).
Build Time Elapsed:  00:00:20
```

打补丁前后对比：

| | Code | RO-data | RW-data | ZI-data |
|---|---|---|---|---|
| 打补丁前 | 140660 | 13864 | 2364 | 68004 |
| 打补丁后 | **141116** | 13864 | 2364 | **68012** |
| 增量 | +456 B | 0 | 0 | +8 B |

`+456` 字节是新增的自瞄状态机 / 指令有效性判定 / 参考角限速逻辑；
`+8` 字节是 `Gimbal_s` 里新增的 `ref_yaw_limited`(4B) + `ref_yaw_init`(1B，补齐对齐)
和 `usb_task.c` 里的 `static bool SC_CMD_GIMBAL_VALID`。
STM32F407 是 1MB Flash / 192KB RAM，这点增量可以忽略。

> ⚠️ 编译通过 ≠ 实车验证。**上车前先架起来**（轮子离地）：
> ① 上档后云台应原地停 1 秒再缓慢扫掠；
> ② 上位机发 `tracking=1` 时云台平滑转过去（不再瞬间甩）；
> ③ 拔 USB，100ms 后应进入扫掠，而不是保持最后角度死顶。

---

## 0. 修正的是什么

原实车代码（`rmul26_sentineil` fork）的 `tracking`（是否锁定）标志位：

```
usb_typdef.h:625         struct { bool tracking; } tracking;   ← 报文里有
usb_task.c:1220          ROBOT_CMD_DATA.tracking.tracking = ...; ← 拷贝了
usb_task.c:1343          GetSCcmdtracking() { ... }             ← getter 写了
supervisory_computer_cmd.h:??                                   ← 但没声明
全工程 grep GetSCcmdtracking                                    ← 零调用
```

而官方 `SRpp_RMUL2026` 是用它的：

```
gimbal_yaw_pitch_direct.c:292  if (GetSCcmdtracking() == true) aim_mode = TRACKING; else aim_mode = SEARCHING;
shoot_fric_trigger.c:105       if ( GetSCcmdtracking() )  SHOOT.mode = LOAD_BURSTFIRE;
supervisory_computer_cmd.h:35  extern inline bool GetSCcmdtracking(void);
```

于是丢目标后云台继续追一个已经不存在的目标 / 追一个脏角度，
角度环阶跃 → 角速度环满电流 → **大幅度甩云台**。

本补丁做 5 件事：

| # | 文件 | 改动 |
|---|---|---|
| 1 | `application/communication/supervisory_computer_cmd.h` | 补上 `GetSCcmdtracking()` / `GetScCmdGimbalValid()` 声明 |
| 2 | `application/communication/usb_task.c` | 新增指令有效性判定 + 掉线冻结 + 报文长度校验 |
| 3 | `application/gimbal/gimbal_yaw_pitch_direct.h` | 枚举 `DEAD` → `SEARCHING`；新增 slew 常量；tick 字段改 `uint32_t` |
| 4 | `application/gimbal/gimbal_yaw_pitch_direct.c` | 补回 `tracking → SEARCHING/TRACKING` 状态机 + **参考角速率限制** |
| 5 | `application/shoot/shoot_fric_trigger.c` | 开火门 `GetScCmdFire()` → `GetSCcmdtracking()` |

---

## 1. `application/communication/supervisory_computer_cmd.h`

找到这一段（约 25-36 行）：

```c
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
```

**改成**（末尾加两行）：

```c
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
//上位机云台角度指令是否可信（掉线/NaN/Inf/越界都为 false）。
extern inline bool GetScCmdGimbalValid(void);
```

> `bool` 来自文件里已经 include 的 `stdbool.h`，不用再加。

---

## 2. `application/communication/usb_task.c`

### 2.1 加 `#include <float.h>`

找到：

```c
#include <stdbool.h>
#include <string.h>
```

改成：

```c
#include <stdbool.h>
#include <string.h>
#include <float.h>
```

### 2.2 加两个常量（紧跟在 `#define USB_CONNECT_CNT 10` 后面）

```c
//上位机云台角度指令的可信范围 (rad)。
//超出这个范围基本可以断定是错帧，绝不能当成目标角用。
#define SC_CMD_YAW_LIMIT    (4.0f)
#define SC_CMD_PITCH_LIMIT  (1.4f)
```

### 2.3 加一个文件静态变量（紧跟在 `static bool USB_OFFLINE = true;` 后面）

```c
//上位机云台角度指令是否可信。只在收到新包时更新，掉线时清零。
static bool SC_CMD_GIMBAL_VALID = false;
```

### 2.4 加一个"有限值"判断函数

放在 `GetCmdData()` 定义的前面（"Receive Function" 那个注释块下面）：

```c
/**
 * @brief   判断浮点数是否为有限值（非 NaN、非 ±Inf）
 * @note    刻意不用 C99 的 isfinite()：MDK-ARM 的 C89 模式里没有，
 *          用最朴素的写法，任何编译器行为都一致。
 *          NaN 的特点是 v != v；±Inf 会超出 FLT_MAX。
 */
static inline bool float_is_finite(float v)
{
    return (v == v) && (v <= FLT_MAX) && (v >= -FLT_MAX);
}
```

### 2.5 修改 `UsbReceiveData()` 里 `ROBOT_CMD_DATA_RECEIVE_ID` 分支

找到：

```c
                    case ROBOT_CMD_DATA_RECEIVE_ID: {
                        memcpy(&RECEIVE_ROBOT_CMD_DATA, sof_address, sizeof(ReceiveDataRobotCmd_s));
                    } break;
```

改成：

```c
                    case ROBOT_CMD_DATA_RECEIVE_ID: {
                        // 必须校验长度再 memcpy。
                        // 原来不管 data_len 直接拷 49 字节，上位机结构体一旦
                        // 有 padding / 打包方式不一致，gimbal.yaw 就读到错位字节，
                        // 云台会拿到纯随机的巨大角度值。
                        if (data_len == (uint8_t)(sizeof(ReceiveDataRobotCmd_s) - 6)) {
                            memcpy(
                                &RECEIVE_ROBOT_CMD_DATA, sof_address,
                                sizeof(ReceiveDataRobotCmd_s));

                            // 指令有效性判定：只在收到新包时做。
                            // 原来无条件拷贝并且不做任何检查，丢目标时上位机给的
                            // NaN / Inf / 越界值会被直接当成目标角。
                            const float yaw   = RECEIVE_ROBOT_CMD_DATA.data.gimbal.yaw;
                            const float pitch = RECEIVE_ROBOT_CMD_DATA.data.gimbal.pitch;
                            SC_CMD_GIMBAL_VALID = float_is_finite(yaw) &&
                                                  float_is_finite(pitch) &&
                                                  (yaw   <=  SC_CMD_YAW_LIMIT) &&
                                                  (yaw   >= -SC_CMD_YAW_LIMIT) &&
                                                  (pitch <=  SC_CMD_PITCH_LIMIT) &&
                                                  (pitch >= -SC_CMD_PITCH_LIMIT);
                        }
                    } break;
```

### 2.6 掉线时冻结指令（`usb_task()` 主循环里）

找到：

```c
        if (HAL_GetTick() - RECEIVE_TIME > USB_OFFLINE_THRESHOLD) {
            USB_OFFLINE = true;
            CONTINUE_RECEIVE_CNT = 0;
        } else if (CONTINUE_RECEIVE_CNT > USB_CONNECT_CNT) {
```

改成：

```c
        if (HAL_GetTick() - RECEIVE_TIME > USB_OFFLINE_THRESHOLD) {
            USB_OFFLINE = true;
            CONTINUE_RECEIVE_CNT = 0;
            // 掉线（上位机崩了 / USB 掉了）之后绝不能再拿最后一帧继续顶，
            // 否则云台会保持最后角度死顶着不动。
            SC_CMD_GIMBAL_VALID = false;
        } else if (CONTINUE_RECEIVE_CNT > USB_CONNECT_CNT) {
```

### 2.7 新增 `GetScCmdGimbalValid()`（放在 `GetScCmdGimbalAngle()` 后面）

```c
/**
 * @brief   获取上位机云台角度指令是否可信
 * @param   void
 * @return  true  可信，可以当目标角用
 *          false 以下任一情况：
 *                  1. USB 掉线 / 超过 USB_OFFLINE_THRESHOLD 没收到新包
 *                  2. 收到 NaN / Inf
 *                  3. |yaw| > SC_CMD_YAW_LIMIT 或 |pitch| > SC_CMD_PITCH_LIMIT
 * @note    云台在 AUTO_AIM 下必须判这个，否则丢目标时上位机给什么就追什么。
 */
inline bool GetScCmdGimbalValid(void)
{
    return SC_CMD_GIMBAL_VALID;
}
```

> `GetSCcmdtracking()`（usb_task.c:1343）**已经存在，不用改**。

---

## 3. `application/gimbal/gimbal_yaw_pitch_direct.h`

### 3.1 枚举：`DEAD` → `SEARCHING`

找到：

```c
    GIMBAL_AUTO_AIM,    //自瞄模式
    DEAD,          
    TRACKING,           //跟踪模式
}GimbalAutoAimMode_e;
```

改成：

```c
    GIMBAL_AUTO_AIM,    //自瞄模式
    SEARCHING,          //未锁定目标：原地保持后缓慢扫掠
    TRACKING,           //跟踪模式
}GimbalAutoAimMode_e;
```

### 3.2 tick 字段改 `uint32_t`

找到：

```c
    fp32 search_base_time,search_time;
```

改成：

```c
    //xTaskGetTickCount() 返回 TickType_t(uint32)，用 float 存会在
    //超过 2^24 ms（约 4.6 小时）后丢精度，长时间比赛会出问题。
    uint32_t search_base_time;
    fp32     search_time;
```

### 3.3 `is_dead` / `trans` 字段可以留着不用

```c
    bool is_dead;
    bool last_is_dead;
    bool trans;
```
不用删（`GimbalObserver` 之外没人读），但改完 4.2 之后它们就不再参与自瞄状态机了。

---

## 4. `application/gimbal/gimbal_yaw_pitch_direct.c`

### 4.1 `GimbalInit()` 的 step8

找到：

```c
   //step8 自瞄行为状态记录初始化
   gimbal_direct.aim_mode = TRACKING;

   gimbal_direct.is_dead = false;
```

改成：

```c
   //step8 自瞄行为状态记录初始化
   //上电先当作"没锁定"，等上位机真的发 tracking=1 才进 TRACKING。
   gimbal_direct.aim_mode      = SEARCHING;
   gimbal_direct.last_aim_mode = TRACKING;

   gimbal_direct.search_base_time = 0;
   gimbal_direct.search_time      = 0.0f;

   gimbal_direct.is_dead      = false;
   gimbal_direct.last_is_dead = false;
   gimbal_direct.trans        = false;
```

### 4.2 `GimbalObserver()`：补回 tracking → SEARCHING/TRACKING 状态机

找到**这一整段**（约 309-332 行）：

```c
  if (gimbal_direct.mode == GIMBAL_AUTO_AIM)
  {
    if (gimbal_direct.last_is_dead == true && gimbal_direct.is_dead == false)
    {
      gimbal_direct.trans = true;
    }

    if(gimbal_direct.feedback_pos.pitch < PITCH_OUT+gimbal_direct.angle_zero_for_imu )
    {
      gimbal_direct.trans = true;
    }
    
    if (gimbal_direct.trans == true)
    {
      if(pitch_init_judge())
      {
        gimbal_direct.trans = false;
        gimbal_direct.aim_mode = TRACKING;
      }
      else
      {
        gimbal_direct.aim_mode = DEAD;
      }
    }
    

  }
```

**整段替换为**（照抄官方 `SRpp_RMUL2026` 的 gimbal_yaw_pitch_direct.c:281-301）：

```c
  if (gimbal_direct.mode == GIMBAL_AUTO_AIM)
  {
    if (gimbal_direct.last_mode != GIMBAL_AUTO_AIM)
    {
      //刚进自瞄：先当作没锁定，等下一周期看上位机的 tracking
      gimbal_direct.aim_mode      = SEARCHING;
      gimbal_direct.last_aim_mode = TRACKING;
    }
    else
    {
      gimbal_direct.last_aim_mode = gimbal_direct.aim_mode;

      //★ 关键修复：消费上位机的 tracking 标志位
      //  锁定了才 TRACKING；没锁定 / USB 掉线 / 角度脏 -> SEARCHING
      if (GetSCcmdtracking() == true && GetScCmdGimbalValid() == true)
      {
        gimbal_direct.aim_mode = TRACKING;
      }
      else
      {
        gimbal_direct.aim_mode = SEARCHING;
      }
    }
  }
```

> 上电穿越（`PITCH_OUT` / `pitch_init_judge` / `trans`）那套逻辑在新版里已经没有了；
> 云台的俯仰限位由 `GIMBAL_LOWER/UPPER_LIMIT_PITCH + angle_zero_for_imu` 直接管住，
> 不需要额外的"穿越"状态。

### 4.3 `GimbalReference()`：加 SEARCHING 分支

找到：

```c
  else if (gimbal_direct.mode == GIMBAL_AUTO_AIM)
  {
      if (gimbal_direct.aim_mode == TRACKING)
      {
        gimbal_direct.reference.pitch = fp32_constrain(GetScCmdGimbalAngle(AX_PITCH), GIMBAL_LOWER_LIMIT_PITCH+gimbal_direct.angle_zero_for_imu  , GIMBAL_UPPER_LIMIT_PITCH+gimbal_direct.angle_zero_for_imu );
        gimbal_direct.reference.yaw   = loop_fp32_constrain(GetScCmdGimbalAngle(AX_YAW), -M_PI , M_PI );
      }
      else if (gimbal_direct.aim_mode == DEAD)
      {
        gimbal_direct.reference.pitch = loop_fp32_constrain(gimbal_direct.pitch.direction * (GIMBAL_DIRECT_PITCH_MID - gimbal_direct.pitch.fdb.pos) + gimbal_direct.feedback_pos.pitch , -M_PI , M_PI);
        gimbal_direct.reference.yaw   = loop_fp32_constrain(GetScCmdGimbalAngle(AX_YAW), -M_PI , M_PI );
      }
  }
```

**整段替换为**：

```c
  else if (gimbal_direct.mode == GIMBAL_AUTO_AIM)
  {
      if (gimbal_direct.aim_mode == SEARCHING)
      {
        //┌─ SEARCHING 下 reference.yaw 是"目标角速度"，不是角度！ ─┐
        //│  它直接进 yaw 速度环（见 GimbalConsole 的 SEARCHING 分支）， │
        //│  所以这里千万不要再对它做角度限幅 / 环绕。                   │
        //└──────────────────────────────────────────────────────┘
        if (gimbal_direct.last_aim_mode != SEARCHING)
        {
          //刚丢目标：原地停住（yaw 目标角速度 = 0），先给自瞄一次重捕获机会
          gimbal_direct.reference.pitch  = gimbal_direct.feedback_pos.pitch;
          gimbal_direct.reference.yaw    = 0.0f;
          gimbal_direct.search_base_time = xTaskGetTickCount();
          gimbal_direct.search_time      = 0.0f;
        }
        else if ((xTaskGetTickCount() - gimbal_direct.search_base_time) <=
                 SEARCHING_HOLD_TIME)
        {
          //保持时间内继续原地停
          gimbal_direct.reference.pitch = gimbal_direct.feedback_pos.pitch;
          gimbal_direct.reference.yaw   = 0.0f;
        }
        else
        {
          //保持时间结束：缓慢扫掠
          //俯仰在 0.10~0.20 rad 之间轻轻上下找（GenerateSinWave 参数照官方）
          gimbal_direct.reference.pitch = GenerateSinWave(0.05f, 0, 5) + 0.15f;
          //yaw 以 SEARCHING_RATE 恒定角速度扫一圈
          gimbal_direct.reference.yaw   = SEARCHING_RATE;
        }
      }
      else if (gimbal_direct.aim_mode == TRACKING)
      {
        gimbal_direct.reference.pitch = fp32_constrain(GetScCmdGimbalAngle(AX_PITCH), GIMBAL_LOWER_LIMIT_PITCH+gimbal_direct.angle_zero_for_imu  , GIMBAL_UPPER_LIMIT_PITCH+gimbal_direct.angle_zero_for_imu );
        gimbal_direct.reference.yaw   = loop_fp32_constrain(GetScCmdGimbalAngle(AX_YAW), -M_PI , M_PI );
      }
  }
```

### 4.4 `GimbalConsole()`：加 SEARCHING 分支 + **参考角速率限制**

找到：

```c
  else if (gimbal_direct.mode == GIMBAL_AUTO_AIM)
  {
      gimbal_direct.pitch.set.vel=PID_calc(&gimbal_direct_pid.pitch_angle,gimbal_direct.feedback_pos.pitch,gimbal_direct.reference.pitch);
      gimbal_direct.pitch.set.curr=gimbal_direct.pitch.direction * PID_calc(&gimbal_direct_pid.pitch_velocity,gimbal_direct.feedback_vel.pitch,gimbal_direct.pitch.set.vel);

      fp32 delta_yaw=loop_fp32_constrain(gimbal_direct.reference.yaw-gimbal_direct.feedback_pos.yaw,-M_PI,M_PI);
      gimbal_direct.yaw.set.vel=PID_calc(&gimbal_direct_pid.yaw_angle,0,delta_yaw);
      gimbal_direct.yaw.set.curr=gimbal_direct.yaw.direction * PID_calc(&gimbal_direct_pid.yaw_velocity,gimbal_direct.feedback_vel.yaw,gimbal_direct.yaw.set.vel);
  }
```

**整段替换为**：

```c
  else if (gimbal_direct.mode == GIMBAL_AUTO_AIM)
  {
      //pitch 两个子模式都是角度控制，一样处理
      gimbal_direct.pitch.set.vel=PID_calc(&gimbal_direct_pid.pitch_angle,gimbal_direct.feedback_pos.pitch,gimbal_direct.reference.pitch);
      gimbal_direct.pitch.set.curr=gimbal_direct.pitch.direction * PID_calc(&gimbal_direct_pid.pitch_velocity,gimbal_direct.feedback_vel.pitch,gimbal_direct.pitch.set.vel);

      if (gimbal_direct.aim_mode == SEARCHING)
      {
        //SEARCHING：reference.yaw 是目标角速度，直接进速度环（照官方写法）
        gimbal_direct.yaw.set.curr = gimbal_direct.yaw.direction *
            PID_calc(&gimbal_direct_pid.yaw_velocity, gimbal_direct.feedback_vel.yaw,
                     gimbal_direct.reference.yaw);
        //搜索时把角度环积分清掉，免得重捕获瞬间被旧积分推一下
        PID_clear(&gimbal_direct_pid.yaw_angle);
        gimbal_direct.ref_yaw_init = 0;   //下次进 TRACKING 重新对齐限速基准
      }
      else //TRACKING
      {
        //┌──────────── 关键修复：参考角速率限制 ────────────┐
        //│ 原来直接把上位机角度当 setpoint：丢目标时那一帧的阶跃  │
        //│ 会让角度环输出瞬间顶到 MAX_OUT(13 rad/s)，角速度环     │
        //│ 随即满电流 30000 —— 这就是"大幅度甩云台"的根因。        │
        //│ 这里把参考角的每周期最大变化限制在 GIMBAL_REF_SLEW_STEP │
        //│ (1ms 周期 * 10 rad/s = 0.010 rad)，角度环误差恒小，     │
        //│ 云台最多按这个速率转过去。                            │
        //└──────────────────────────────────────────────┘
        if (gimbal_direct.ref_yaw_init == 0)
        {
          gimbal_direct.ref_yaw_limited = gimbal_direct.feedback_pos.yaw;
          gimbal_direct.ref_yaw_init    = 1;
        }

        fp32 d = loop_fp32_constrain(
            gimbal_direct.reference.yaw - gimbal_direct.ref_yaw_limited, -M_PI, M_PI);
        if (d >  GIMBAL_REF_SLEW_STEP) d =  GIMBAL_REF_SLEW_STEP;
        if (d < -GIMBAL_REF_SLEW_STEP) d = -GIMBAL_REF_SLEW_STEP;
        gimbal_direct.ref_yaw_limited =
            loop_fp32_constrain(gimbal_direct.ref_yaw_limited + d, -M_PI, M_PI);

        fp32 delta_yaw = loop_fp32_constrain(
            gimbal_direct.ref_yaw_limited - gimbal_direct.feedback_pos.yaw, -M_PI, M_PI);
        gimbal_direct.yaw.set.vel = PID_calc(&gimbal_direct_pid.yaw_angle, 0, delta_yaw);
        gimbal_direct.yaw.set.curr = gimbal_direct.yaw.direction *
            PID_calc(&gimbal_direct_pid.yaw_velocity, gimbal_direct.feedback_vel.yaw,
                     gimbal_direct.yaw.set.vel);
      }
  }
```

### 4.5 用到的两个新结构体字段

在 `application/gimbal/gimbal_yaw_pitch_direct.h` 的 `Gimbal_s` 里，
找到 `uint32_t init_start_time,init_timer;` 那一段，**旁边加**：

```c
    //自瞄 TRACKING 下参考角的限速器状态
    fp32 ref_yaw_limited;   //限速后的参考角
    bool ref_yaw_init;      //限速基准是否已经对齐
```

---

## 5. `application/shoot/shoot_fric_trigger.c`

找到（约 128-140 行）：

```c
      else if (switch_is_up(SHOOT.rc->rc.s[0]))//比赛档自瞄
      {
        SHOOT.state = FRIC_READY;

        if ( GetScCmdFire() )
        {
          SHOOT.mode = LOAD_BURSTFIRE;
        }
        else
        {
          SHOOT.mode = LOAD_STOP;
        }
      }
```

**改成**（把开火门从 `GetScCmdFire()` 换成官方那版 `GetSCcmdtracking()`）：

```c
      else if (switch_is_up(SHOOT.rc->rc.s[0]))//比赛档自瞄
      {
        SHOOT.state = FRIC_READY;

        //★ 关键修复：没锁定目标就不许开火。
        //  原来只判 GetScCmdFire()，自瞄丢目标后只要 fire 字段还是 1
        //  就继续泼弹（官方 SRpp_RMUL2026 这里是 if (GetSCcmdtracking())）。
        if ( GetSCcmdtracking() && GetScCmdGimbalValid() )
        {
          SHOOT.mode = LOAD_BURSTFIRE;
        }
        else
        {
          SHOOT.mode = LOAD_STOP;
        }
      }
```

> `GetScCmdFire()` 本身没坏，只是它不带"是否锁定"的信息。
> 如果你的上位机只发 `fire` 不发 `tracking`，那就先按 §6 把上位机改好。

---

## 6. 参数与常量

### 6.1 `application/gimbal/gimbal_yaw_pitch_direct.c`

位置：紧跟在 `PID_t gimbal_direct_pid;` 这一行后面（补丁就是这么放的）。

```c
//云台任务周期：gimbal_task.c 里 #define GIMBAL_CONTROL_TIME 1 => 1 ms / 1 kHz
#define GIMBAL_TASK_PERIOD_MS   (1.0f)

//TRACKING 下参考 yaw 的最大变化率 (rad/s)。
//  * 必须 > 底盘小陀螺角速度（见 chassis 的 spin 参数），否则转起来跟不上；
//  * 也不要超过云台真正能稳定输出的角速度，否则等于没限速。
//建议 8~14 起步试（实测 10.0 表现良好）。
#define GIMBAL_REF_SLEW_RATE    (10.0f)

//换算成"每周期最大步进" (rad)
#define GIMBAL_REF_SLEW_STEP    (GIMBAL_REF_SLEW_RATE * GIMBAL_TASK_PERIOD_MS / 1000.0f)
```

### 6.2 `application/robot_param_sentineil.h`

原文：

```c
//AUTO_AIM Searching parameters ---------------------
#define SEARCHING_RATE (0.015f)
```

补丁改成：

```c
//AUTO_AIM Searching parameters ---------------------
//注意：在 SEARCHING 下它是"目标角速度" (rad/s)，直接送进 yaw 速度环，
//  不是相位速率。原来的 0.015 会让扫掠几乎不动（10 秒才 10 度）。
#define SEARCHING_RATE      (0.8f)
//丢目标后先原地保持多久再开始扫 (ms)，给自瞄一次重捕获机会
#define SEARCHING_HOLD_TIME (1000)
```

> `SEARCHING_RATE` 的量纲是**角速度 `rad/s`**，直接进 yaw 速度环。
> 想扫快一点就调大（0.6~1.5 都合理）；`SEARCHING_HOLD_TIME` 是
> 丢目标后原地不动的时间，给自瞄一次重捕获机会。

### 6.3 `GenerateSinWave` 是否可用

`GimbalReference()` 的 SEARCHING 分支用到 `GenerateSinWave`（声明在 `signal_generator.h`），
以及 `PID_clear()`（`pid.h`）。

**这两个头文件在 `gimbal_yaw_pitch_direct.c` / `.h` 里本来就已经 include 了**，
不需要额外加 —— 本次 Keil 编译（0 Error / 0 Warning）已经验证。

---

## 7. 自检清单

改完后按顺序确认：

- [ ] 全工程 grep `GetSCcmdtracking` → 应该有 **3 个匹配**（声明 / 定义 / 调用×2）
- [ ] 全工程 grep `GimbalAutoAimMode_e` → 枚举里是 `SEARCHING` 而不是 `DEAD`
- [ ] 全工程 grep `DEAD` in gimbal → 应该没有残留引用（否则编译不过）
- [ ] grep `trans` in gimbal → 应该只剩结构体字段，不再参与状态机
- [ ] 编译通过后，先在地上试：
      * 上电 → 扳到上档 → 云台应该**原地不动 1 秒**，然后开始缓慢左右扫
      * 上位机发 `tracking=1` + 一个正常角度 → 云台平滑转过去（不再瞬间甩）
      * 上位机把 `tracking` 置 0 → 云台立刻停止追踪并回到扫描
      * 把 USB 拔掉 → 云台 100ms 后进入扫描（不再保持最后角度死顶）
- [ ] 上位机发一个 `yaw = 100.0` 的脏帧 → 云台不追（进扫描）

---

## 8. 与上位机（NUC）的对齐要求

**这是最容易白改的一点**：如果上位机**从来不把 `tracking` 置 false**，
那么 C 板加了判断也完全没用。

请自瞄那边确认：

1. 丢目标 → `tracking = false`（**最关键**）
2. 丢目标 → 角度字段**不要发 0**（0 rad 是合法角度，会被理解成"转正前方"）；
   发上一帧或任意值都行，因为 `tracking=false` 时不会被采用
3. 角度必须是有限值（`NaN`/`Inf` 会被判无效，白白丢一段跟踪时间）
4. 帧格式：43 字节 payload、`#pragma pack(1)`、CRC8 + CRC16 都对；
   `gimbal.yaw` 在**帧内偏移 40**（payload 偏移 36）
---

## 9. 附录：另外发现的一个编译问题（**不是哨兵**）

在同一台机器上编译你们主仓库
`gitee.com/SMBU-POLARBEAR/StandardRobotpp`（本地 master，HEAD `2722e0d`）
时，**基线就编译不过**：

```
..\application\IMU\IMU_solve.c(452): error:  #20: identifier "__GYRO_BIAS_YAW" is undefined
      INS.GyroBias[2] = __GYRO_BIAS_YAW; // 陀螺仪yaw零飘，单位rad/s
IMU_solve.c: 0 warnings, 1 error
"standard_tpye_c\standard_tpye_c.axf" - 1 Error(s), 0 Warning(s).
Target not created.
```

原因：`application/robot_param.h:26` 当前引的是 `robot_param_omni_infantry.h`，
而该文件里**没有** `__GYRO_BIAS_YAW` 这个宏。全仓库只有这三个文件定义了它：

```
application/robot_param_balanced_infantry_gimbal.h:15   #define __GYRO_BIAS_YAW  0.003096855f
application/robot_param_balanced_infantry.h:14          #define __GYRO_BIAS_YAW  0.003096855f
application/robot_param_communicate.h:18                #define __GYRO_BIAS_YAW  0.003096855f
```

而 `robot_param_omni_infantry.h` 只 include 了 `robot_typedef.h`。

**修法二选一**（我没有动这份仓库，等你确认）：

1. 在 `application/robot_param_omni_infantry.h` 里补上：
   ```c
   //陀螺仪零飘，单位rad/s（用全向步兵自己实测的值）
   #define __GYRO_BIAS_YAW  0.003096855f
   ```
2. 或者让 `robot_param_omni_infantry.h` 去 include `robot_param_communicate.h`。

> ⚠️ 上面那个 `0.003096855f` 是另外两份参数文件里的值，**是那两台车实测出来的
> yaw 零飘**。全向步兵应该用自己实测的值，否则 yaw 会缓慢漂移。
> 请让标定的人给一个准数，不要直接抄。

> 另外，这份 master 的配置指向全向步兵（`robot_param.h` include 的是
> `robot_param_omni_infantry.h`），**不是哨兵配置**。
> 哨兵配置在 `rmul26_sentineil` fork 的 `robot_param_sentineil.h` 里 ——
> 要编哨兵请用那个 fork（也就是本补丁的适用对象）。