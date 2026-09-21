# 自瞄安全门：丢目标后"大幅度甩云台"事故分析与修复

> 本文对应实车反馈：
> **"测试自瞄时追踪装甲板，丢目标后云台大幅度转动、完全丢掉目标。"**
>
> 结论：**不是调参问题，是 `tracking`（是否锁定）标志位的接线被删掉了。**
> 云台无条件跟随上位机给的绝对角，丢目标后上位机吐出的任何脏值
> （保留上一帧 / 置 0 / NaN / Inf）都会被当成合法目标执行。

---

## 1. 事故机理（一句话）

上位机报文里本来有一个 `tracking` 字段，官方新版用它把云台切到 `SEARCHING` 扫描态；
**实车那份 fork 把这条线整条摘掉了**，于是丢目标后：

```
上位机给一个脏角度
  -> C 板 GetScCmdGimbalAngle() 无条件返回（连范围检查都没有）
  -> reference.yaw 被赋成该值（阶跃）
  -> 角度环误差一步到 3 rad，Kp=15 -> 45，被钳到 MAX_OUT 13 rad/s
  -> 角速度环误差 13 rad/s，Kp=20000 -> 260000，直接打满 30000 电流
  -> 云台满力矩甩过去
  -> 甩的过程中速度环积分充满（KI=2.0 / MAX_IOUT=12000，占满量程 40%）
  -> 目标回来后积分还在往反方向推 -> 二次过冲 -> 彻底丢目标
```

参数出处：`application/robot_param_sentineil.h:135-145`

```c
#define KP_GIMBAL_YAW_ANGLE          (15.0f)
#define MAX_OUT_GIMBAL_YAW_ANGLE     (13.0f)     // rad/s，约 745 °/s
#define KP_GIMBAL_YAW_VELOCITY       (20000.0f)
#define KI_GIMBAL_YAW_VELOCITY       (2.0f)
#define MAX_IOUT_GIMBAL_YAW_VELOCITY (12000.0f)
#define MAX_OUT_GIMBAL_YAW_VELOCITY  (30000.0f)  // 满量程电流
```

---

## 2. 证据链

### 2.1 `tracking` 字段存在，但三个零件少接一根线

```c
// ⚠️ 本节的引用描述的是"交付时未打补丁"的那份 rmul26_sentineil fork。
//    工作区里的 StandardRobotpp-sentry/ 已经打过 firmware/legacy-cboard-fix
//    的补丁，在里面 grep 会看到修复后的状态、行号也不同。

// application/typedef/usb_typdef.h:625-626   报文里真的有这个字段
struct { bool tracking; } __packed__ tracking;

// application/communication/usb_task.c:1262  GetCmdData 也在拷贝
ROBOT_CMD_DATA.tracking.tracking = RECEIVE_ROBOT_CMD_DATA.data.tracking.tracking;

// application/communication/usb_task.c:1399  getter 也写了（打补丁后；未打补丁时约 :1343）
inline bool GetSCcmdtracking(void) { return ROBOT_CMD_DATA.tracking.tracking; }
```

但是：

| 检查项 | 结果 |
|---|---|
| `supervisory_computer_cmd.h` 里的声明 | **没有**（别的 .c 文件连调用都编译不过） |
| 全工程 grep `GetSCcmdtracking` | **只有定义处 1 个匹配，零调用** |

> ⚠️ 上面两行说的是**未打补丁**的 fork。工作副本 `StandardRobotpp-sentry/`
> 已打 `firmware/legacy-cboard-fix` 补丁，因此会有 5 处匹配
> （`supervisory_computer_cmd.h:37` 声明 + `usb_task.c:1399` 定义 + gimbal/shoot 两处调用）。
> 换句话说：**仓库里那份已经是修好的 C 板代码**，本节保留的是事故当时的证据链。

### 2.2 官方新版有这条线，实车分支被删了

| | 官方 `SRpp_RMUL2026` | 实车 fork `rmul26_sentineil` |
|---|---|---|
| 自瞄子模式枚举 | `SEARCHING, TRACKING` | `DEAD, TRACKING`（SEARCHING 被换掉） |
| `GimbalInit` | `aim_mode = SEARCHING`（c:176） | `aim_mode = TRACKING`（c:193） |
| `GimbalObserver` 每周期 | `if (GetSCcmdtracking()) aim_mode=TRACKING; else aim_mode=SEARCHING;`（c:292-299） | **无** |
| `GimbalReference` | 有 SEARCHING 分支（c:348-368） | **无** |
| 头文件声明 | `supervisory_computer_cmd.h:35` 有 | **没有** |
| 开火门 | `if (GetSCcmdtracking())`（shoot_fric_trigger.c:105） | `if (GetScCmdFire())`（:132），无门 |
| `GetSCcmdtracking` 调用点 | gimbal + shoot 共 2 处 | **0 处** |

> 旁证：实车 fork 的 `robot_param_sentineil.h:163` **还留着** `SEARCHING_RATE`
> （值 `0.8f`，语义是"目标角速度 rad/s"，见该文件 160-165 行的注释），
> `gimbal_yaw_pitch_direct.h:104` **还留着** `search_base_time, search_time` 字段，
> 但 .c 实现已经换回旧逻辑 —— 是"回退"，不是"从来没写过"。

### 2.3 `aim_mode` 稳态永远是 TRACKING

实车 fork 里 `aim_mode` 只在"上电穿越"分支里被写过
（未打补丁时在 `gimbal_yaw_pitch_direct.c:326` / `:330`；打了补丁后这段在
`:349` / `:353`，且多出了 `GetSCcmdtracking()` 判定），
而这两处都在 `if (gimbal_direct.trans == true)` 里面。
`trans` 是**上电穿越**标志（pitch 低于 `PITCH_OUT = -0.69` 时先抬起来），
稳定运行后恒为 false，所以：

- `aim_mode` **永远停在 TRACKING**
- `DEAD` 不是"丢目标"，它是 `get_hp() <= 0`（被打死，见 c:267-276）

### 2.4 顺带挖出的三个地雷

**(a) `loop_fp32_constrain` 是 while 循环，`+Inf` 会死循环**

`components/algorithm/user_lib.c`：

```c
if (Input > maxValue) { while (Input > maxValue) Input -= len; }
// Input = +Inf -> Inf - 2*pi == Inf -> 永不退出 -> 云台任务挂死
```

上位机解算角度时除零 / 目标距离趋零很容易产出 `Inf` 或 `1e30` 这类值。
（`NaN` 不会死循环，因为比较全为 false，但会一路污染 PID 和 `CanCmdDjiMotor`。）

**(b) USB 掉线保护是摆设**

```
usb_task.c:291   Publish(&USB_OFFLINE, USB_OFFLINE_NAME);   ← 广播出去了
```
全工程 `USB_OFFLINE` 的订阅者数量 = **0**。
`GetUsbStatus()` 只在 `supervisory_computer_cmd.h:26` 声明，**没有定义**。
`GetCmdData()`（`usb_task.c:1245`）无条件拷贝（未打补丁的 fork 里没有 `USB_OFFLINE` 判定）。
→ NUC 崩了 / USB 拔了，云台**保持最后角度死顶着不动**。

**(c) 报文长度不校验**

`usb_task.c:700-718`（**未打补丁**的 fork；打过 `firmware/legacy-cboard-fix`
补丁的 `StandardRobotpp-sentry/` 在 `:710-718` 已经加了长度校验）：

```c
uint8_t data_len = sof_address[1];   // 读出来了
case ROBOT_CMD_DATA_RECEIVE_ID:
    memcpy(&RECEIVE_ROBOT_CMD_DATA, sof_address, sizeof(ReceiveDataRobotCmd_s)); // 但没比对
```

`data_len` 不被校验就直接 `memcpy` 49 字节。NUC 侧结构体一旦有 padding /
打包方式不一致，`gimbal.yaw` 就读到错位字节 → **纯随机的大角度值**。

> 校验用偏移：整帧 49 字节 = 4(头) + 4(时间戳) + 12(速度) + 16(底盘) + 8(云台)
> + 2(射击) + 1(tracking) + 2(CRC16)，
> `gimbal.yaw` 在**帧内偏移 40**（payload 偏移 36）。NUC 侧必须是
> `#pragma pack(1)` 的 43 字节 payload，否则必错。

---

## 3. 修复（NUC 侧，本仓库已实现）

### 3.1 新增 `sentry_control/target_gate.hpp`

把"哪个上游目标可以信"收敛到一处**可单元测试**的逻辑：

| 门 | 作用 |
|---|---|
| 时间 | 报文 > `command_timeout_sec` 未更新 → 退回 SEARCHING，不再朝旧目标顶 |
| 语义 | `tracking == false` 或 `gimbal_valid == false` → 退回 SEARCHING |
| 数值 | `NaN` / `Inf` / `|yaw| > 4.0` / `|pitch| > 1.40` → 退回 SEARCHING |
| **速率** | 参考角按 `aim_max_slew_rad_s` 爬过去，**绝不把阶跃喂给角度环** |

`wrap_pi()` 用 `std::remainder` 且**先挡非有限值**：
非有限返回 0，绝不像原 C 板那样用 while 循环把自己卡死。

### 3.2 `gimbal_controller_node.cpp` 的改动

```cpp
// ❌ 改前：直接赋值 = 给角度环一个阶跃
ref_yaw_   = command_.gimbal_yaw;
ref_pitch_ = std::clamp(command_.gimbal_pitch, pitch_lower_, pitch_upper_);

// ✅ 改后：先过安全门，再过限速器
if (gate_.check(...) == TargetVerdict::kOk) {
    ref_yaw_   = gate_.slew_toward(ref_yaw_, target_yaw_, dt);
    ref_pitch_ = gate_.slew_pitch_toward(ref_pitch_, target_pitch_, dt);
    aim_mode_  = AIM_TRACKING;
} else {
    // 搜索扫描，同样限速
    ref_yaw_ = gate_.slew_toward(ref_yaw_, sweep, dt);
    aim_mode_ = AIM_SEARCHING;
}
```

另外修掉一个和实车同源的坑：

```cpp
// ❌ 改前：NaN 被"修"成 0，而 gimbal_valid 仍是 true
//          => 等于命令云台转向正前方（0 rad 是合法角度！）
if (!std::isfinite(command_.gimbal_yaw)) command_.gimbal_yaw = 0.0f;

// ✅ 改后：整帧判无效，退回搜索
if (!std::isfinite(command_.gimbal_yaw) ||
    !std::isfinite(command_.gimbal_pitch)) {
    command_.gimbal_valid = false;
}
```

### 3.3 搜索扫描修好了

旧版把 `search_rate` 当**相位速率**用：

```
峰值角速度 = search_range * search_rate = 1.2 * 0.015 = 0.018 rad/s
=> 10 秒才动 10 度，等于不扫描
```

现在 `search_velocity` 直接就是**峰值角速度**（rad/s）（代码默认 0.8，yaml 现值 0.5）：

```
d(phase)/dt = search_velocity / search_range
peak d(yaw)/dt = search_range * d(phase)/dt = search_velocity  ✅ (单测验证)
```

### 3.4 射击加了锁定门

`shoot_controller_node.cpp`：

```cpp
// 实车：if (GetScCmdFire()) 直接打 —— 丢目标后只要 fire 还是 1 就继续泼弹
// 官方：if (GetSCcmdtracking())
const bool upstream_fire = cmd_fresh && (command_.fire != 0) &&
                           (!require_tracking_to_fire_ || command_.tracking);
```

`require_tracking_to_fire` 默认 `true`。遥控器手拨开火（`mouse_left`）不受这条限制，
方便检录 / 清弹；调车时可以 `-p require_tracking_to_fire:=false` 临时关掉。

### 3.5 底盘同源问题

```cpp
// ❌ 改前：只把 NaN 置 0，仍然保持 take_over
//          => 操作手以为还能遥控，车却不动
// ✅ 改后：取消接管，回落到遥控器 / 小陀螺
if (!std::isfinite(command_.vx) || ...) { ...; command_.take_over = false; }
```

---

## 4. 新参数速查

| 参数 | 代码默认 | yaml 实际值 | 说明 |
|---|---|---|---|
| `aim_max_slew_rad_s` | 10.0 | **6.0** | 参考 yaw 最大变化率。**必须 > 底盘 `spin_velocity`（默认 6 rad/s）**，否则小陀螺转起来自瞄跟不上；但也不能设成无限制 |
| `aim_max_slew_pitch_rad_s` | 6.0 | **3.0** | 参考 pitch 最大变化率 |
| `aim_yaw_limit_rad` | 4.0 | 4.0 | `abs(上游 yaw)` 超此值判脏帧（丢帧而非跟随） |
| `aim_pitch_limit_rad` | 1.40 | 1.40 | `abs(上游 pitch)` 超此值判脏帧 |
| `command_timeout_sec` | 0.3 | 0.3 | 上游报文最大年龄 |
| `search_velocity` | 0.8 | **0.5** | 搜索扫描峰值角速度 (rad/s) |
| `search_range` | 1.2 | **0.9** | 搜索扫描半幅 (rad) |
| `search_hold_sec` | 0.8 | **1.0** | 丢目标后先原地保持多久再开始扫掠 |
| `require_tracking_to_fire` | true | true | 上游开火是否必须已锁定 |

> ⚠️ **实际生效值以 yaml 为准**（yaml 覆盖代码默认值）。上表加粗的是与代码默认
> 不同的项 —— 只改了代码默认、忘了 yaml 时，就变成"你以为设成 10.0，实际是 6.0"。
> 复核方法见 `SAFETY_BRINGUP.md` 第 0 节。

热更新示例：

```bash
ros2 param set /gimbal_controller aim_max_slew_rad_s 14.0
ros2 param set /shoot_controller require_tracking_to_fire false   # 只在调车时
```

---

## 5. 单元测试（回归防护）

`sentry_control/test/test_unit_chain.cpp` 里新增 6 个测试，直接钉住这次事故：

| 测试 | 钉住什么 |
|---|---|
| `WrapPiIsFiniteSafe` | `wrap_pi(Inf/NaN/1e30)` 必须立刻返回且有限（原 C 板 while 会死循环） |
| `NaNTargetIsRejectedNotZeroed` | **NaN 不许被当成 0 rad**（上一版 node 的 bug） |
| `RejectsStaleNotTrackingAndOutOfRange` | 超时 / 未锁定 / 越界逐项拒绝 |
| `SlewLimiterCapsPerStepMovement` | 3 rad 跳变时单步位移 ≤ `rate*dt`；3 rad 用 300 个 1ms 周期走完 |
| `SlewLimiterTakesShortestPathAcrossPi` | ±pi 附近走最短路径，不绕远 |
| `SearchSweepAchievesRequestedPeakRate` | 扫描峰值角速度 = `search_velocity`，且非有限输入不产出 NaN 目标 |

跑法：

```bash
# 容器内
source /opt/ros/jazzy/setup.bash
/opt/sentry_ws/install/lib/sentry_control/test_unit_chain
```

> ⚠️ NUC 上 push 走的 `docker/rebuild.sh` 带 `-DBUILD_TESTING=OFF`，
> 所以 `ws_install` 里**没有**测试可执行文件。要跑这些回归用例，得单独
> `colcon build`（`BUILD_TESTING=ON`），或直接用镜像做一次完整 build。
> 两个测试文件的用例总数见 `VERIFICATION.md` 第 7.7 节。

---

## 6. 给 NUC 侧（自瞄/视觉）的对接要求

C 板/NUC 控制器这边只是"跟随者"，**丢目标时到底发什么由上位机决定**。
请自瞄那边确认并对齐以下三点，否则控制器这边加再多门也只是兜底：

1. **丢目标时必须把 `tracking` 置 false**（这是最关键的一条）。
   如果自瞄一直发 `tracking = true`，所有安全门都会被绕过。
2. **丢目标时不要发 `0`**。`0 rad` 是一个合法角度，会被理解成
   "命令云台转向正前方"。正确做法是 `tracking = false`，
   角度字段保持上一帧或任意值都行（因为控制器不会采用）。
3. **角度必须是有限值**。`NaN` / `Inf` 会被判无效并退回搜索，
   但会白白丢掉一段跟踪时间。给出坐标解算失败时的兜底赋值。
4. **帧格式必须是 43 字节 payload、`#pragma pack(1)`**（见 §2.4c 的偏移表）。

---

## 7. 实车 C 板代码的修复（备用方案）

如果还需要继续用旧的"全部在 C 板上跑"的固件跑测试，
`firmware/legacy-cboard-fix/` 目录下有一份针对 `rmul26_sentineil` 的补丁，
把官方新版的 `tracking -> SEARCHING` 状态机补回去，并修掉
`Inf` 死循环 / USB 掉线冻结 / 报文长度校验。

> 注意：按 RMCS 架构，C 板刷 `librmcs` 固件后是**纯数据通道**，
> 云台控制已经全部搬到 NUC，所以**主修复在上位机侧**，
> 也就是本仓库的 `sentry_control`。C 板补丁只是回退保底手段。

---

## 8. 参数标定建议

`aim_max_slew_rad_s` 的选取原则：

```
下限：必须 > 底盘小陀螺角速度（chassis_controller.spin_velocity，默认 6.0）
      否则底盘转起来自瞄跟不上，会一直落后于目标。
上限：不要超过云台真正能稳定输出的角速度，否则等于没有限速。
建议：从小往大调 —— 8.0 起步，看云台丢目标时还会不会"甩"，
      再逐步加到刚好跟得上小陀螺为止。
```

`aim_max_slew_pitch_rad_s` 一般 4~8（**yaml 里现用 3.0**，首轮更保守）。
注意两个"行程"不要混：**机械实际行程 ≈ 1.28 rad（73.5°）**，而配置的
**限位跨度只有 0.90 rad**（`pitch_lower -0.66` → `pitch_upper +0.24`，两端都
离机械止点有余量：抬头 4.4°、低头 17.6°）。限速过低会显得"抬头慢"，
过高则在扫掠切换时会点头。实测依据见 `PITCH_SIGN_CALIBRATION.md` 第四节。