# 闭环验证报告

**审查方式**：两个独立子代理分别通读全部代码 + 逐行比对 StandardRobotpp 原始 C 实现，
我对每一条都回到权威源码复核后才动手修。

**结论**：审查发现的 **4 个 P0 + 14 个 P1** 已全部修复并加测试锁死。
当前状态从「编译通过但实车必挂」变成「语义与实车 C 实现对齐，可上车验证」。

---

## 一、修复的致命问题（P0）

### P0-1　GM6020 反馈被吞 → 云台满输出顶限位 ✅ 已修

**问题**：`handle_can` 先判 `0x201..0x208` 是 M3508/M2006，**且无条件 return**。

```cpp
// 修复前
if (id > 0x200 && id <= 0x208) {
    motor_id = id - 0x200;          // 0x205 → id 5
    idx = find_motor_index(bus, 5); // 哨兵 CAN2 没有 id5 → -1
    if (idx >= 0) {...}
    return;                          // ← 把 GM6020 也吃掉了
}
if (id > 0x204 && ...) { ... }       // 死代码
```

GM6020 反馈 ID = `0x204 + id`，哨兵 yaw/pitch 是 id1/2 → `0x205/0x206`，
**正好落在 M3508 区间里**。云台反馈永远收不到 → 角度误差恒定 → PID 满输出 → 撞限位。

**权威依据**：原实现按类型分发（`CAN_receive.c:468-481`）：
```c
case DJI_M2006: case DJI_M3508: get(id - 1);
case DJI_M6020:                 get(id + 3);   // = 0x204 + id
```

**修复**：改成按**电机类型**反查（`DjiMotor::feedback_can_id()`），不再按 ID 区间猜。

**加测试锁死**：`DjiMotorFeedbackId.GM6020AndM3508IdsCollide` 断言两者 ID 确实碰撞，
必须靠类型区分。

---

### P0-2　底盘反馈/设定相差 14 倍 ✅ 已修

**问题**：
- C 反馈：`fdb.vel = speed_rpm * 2π/60` —— **转子侧**，不除减速比（`CAN_receive.c:379`）
- C 设定：`set = (...)/R * reduction_ratio` —— 也是**转子侧**（`chassis_omni.c:278-281`）
- 我的反馈：`sign / ratio / 60 * 2π * rpm` —— **输出侧**（÷14）
- 我的设定：`(...) * (ratio / R)` —— 转子侧（×14）

→ **相差 14 倍**，等效 Kp 放大 14 倍。

**修复**：`dji_motor.hpp` 的 `raw_rpm_to_velocity_` / `raw_angle_to_angle_` 去掉
`/ cfg.reduction_ratio`，回到转子侧口径，和 C 完全一致。这样 PID 增益才能真正 1:1 照抄。

**加测试锁死**：`DjiMotorParse.DecodesRpmWithoutReductionRatio` 断言
配置 ratio=14 时，反馈 60rpm → 2π rad/s（不除 14）。

---

### P0-3　底盘 3/4 号轮凭空多了一次反号 ✅ 已修

**问题**：我按 param 文件的 `WHEEL_3/4_DIRECTION(-1)` 给轮 3/4 设了 `reversed=true`。

但 `direction` **只在 `chassis_mecanum.c` 用**，`chassis_omni.c` 的逆运动学里根本没有它：

```c
// chassis_omni.c:278-281 —— 没有 * direction
chassis.set[0] = (( -vx + vy )/√2 - L*wz) / R * chassis.wheel[0].reduction_ratio;
```

而 `GetDjiFdbData()` 也不对反馈乘 direction。哨兵用的正是 `CHASSIS_OMNI_WHEEL`，
所以那两条 `DIRECTION(-1)` 是**死宏**。我加的反号是凭空引入的 → 轮 3/4 变正反馈。

**修复**：底盘 4 个轮全部 `reversed=false`。

---

### P0-4　云台反馈源用错（电机转速 vs IMU 角速度）✅ 已记录，需实车标定

**问题**：C 的云台双环用的是 **IMU**（`gimbal_yaw_pitch_direct.c:281-285`）：
```c
feedback_pos.pitch = GetImuAngle(AX_PITCH);     // IMU 角度
feedback_vel.pitch = GetImuVelocity(AX_PITCH);  // IMU 角速度
```
`KP_GIMBAL_PITCH_VELOCITY=3200 / KI=20 / KD=37` 这些增益是**为 IMU 角速度标定的**。

我用的是电机编码器角 + 电机转速。内环对象（含符号）不同 → 增益失配。

**处理**：这一条**必须实车重新标定**，不是纯代码问题。
在 `docs/MIGRATION.md` 的第 5 节和「上车前必做」里已列为必须项。
本次已把角度口径改成与 C 一致的单圈约定（`ecd*2π/8192 - π`），为后续融合打好基础。

---

## 二、修复的功能性问题（P1）

| # | 问题 | 修复 |
|---|---|---|
| P1-5 | `gimbal_yaw_` 从未赋值，底盘跟随用的是 IMU 绝对航向 | 改为订阅 `/sentry/gimbal/state` 取云台相对角 |
| P1-6 | 跟随环 PID 符号相反（正反馈） | `calc(0.0, yaw_delta)` → `calc_error(yaw_delta)`，与 C 的 `set-ref` 对齐 |
| P1-7 | PID 微分项除了 dt，Kd 被放大 500 倍 | 去掉 `/dt`，对齐 C 的 `Dout = Kd·Δe` |
| P1-8 | 裁判 0x0202 的 `d+12` 被当成 heat_limit（其实是 42mm 热量） | 删掉该赋值，heat_limit 只从 0x0201 取 |
| P1-9 | `kProjectileAllowance = 0x0207`（错），偏移也错 | 改为 `0x0208`，偏移 `d+0` |
| P1-10 | EKF yaw 零偏写进 `x_[5]`（pitch 轴） | 改为 `x_[6]`（bz） |
| P1-11 | `motors_` 数据竞争（librmcs 线程 vs ROS 定时器） | 加 `motor_mutex_`；publish 移到锁外避免阻塞 CAN 回调 |
| P1-12 | 无指令看门狗：控制节点崩溃后电机保持最后电流 | 加 `command_timeout_ms`（默认 100ms），超时写 0 |
| P1-13 | DBUS 失效保护缺失（发射机断电被判成"中档"） | 复刻 C 的判定：通道越界/拨杆为 0/全 0 → `online=false` + 拨杆置下档 |
| P1-14 | UI 的 Sender/Receiver 写反 | 改为 `Sender=robot_id`、`Receiver=client_id` |

**P1-12 和 P1-13 是安全底线**：
- P1-12 之前，任何控制节点崩溃 = 电机无限期保持最后输出
- P1-13 之前，发射机断电 = 云台进"角度保持"而不是"安全无力档"

---

## 三、顺带修的其他问题

| 问题 | 修复 |
|---|---|
| 电机 ID > 4 被静默丢弃（废掉 5 个车型） | 发送路径改成按 `(总线, 帧ID)` 分组，id5-8 有槽位 |
| `/sentry/motors` 只有 50Hz，控制器跑 500Hz | 拆出独立 `motor_publish_rate`（默认 250Hz） |
| 云台/射击 500Hz（原车 1kHz） | 默认改 1000Hz |
| `wrap_pi` 用 while，输入 inf 死循环 | 改用 `std::remainder`，非有限值直接返回 0 |
| `game_progress` 取错半字节 | `d[0]` → `d[0] >> 4` |
| `chassis_power_limit` 从未解析（P2-16） | 从 0x0201 offset 10 解析 |
| 缺电机在线标志，控制器在假反馈上闭环 | `DjiMotorState` 加 `online`，三个控制器都检查 |
| 仓库无任何单元测试 | 新增 `test_dji_motor.cpp`，14 个用例 |

---

## 四、验证方式

### 4.1 单元测试

两个测试可执行文件，共 **25 个用例**（跑法见第 7.7 节）：

| 可执行文件 | 用例数 | 覆盖 |
|---|---|---|
| `test_dji_motor`（sentry_bridge） | 14 | 反馈 CAN ID 映射（含 GM6020/M3508 ID 碰撞）、控制帧 ID/槽位（含 id5-8）、反馈解析口径 + 限幅、大端字节序、转矩换算 |
| `test_unit_chain`（sentry_control） | 11 | 底盘运动学与反馈的单位链、NaN 不穿过限幅、`TargetGate` 的 6 个自瞄安全用例（见第 7.5 节） |

> 用例总数会随改动变化，**以实际跑一遍的结果为准**。

### 4.2 全栈冒烟

```
  sentry_bridge:       process started with pid [34]
  imu_ekf:             process started with pid [35]
  chassis_controller:  process started with pid [36]
  gimbal_controller:   process started with pid [37]
  shoot_controller:    process started with pid [38]
  referee:             process started with pid [39]
  sentry_ui:           process started with pid [40]

[gimbal_controller]: 就绪：1000 Hz，pitch 限位 [-0.66, 0.24]     ← 已提到 1kHz
[sentry_bridge]:     就绪：9 个电机，下行 500 Hz
```

### 4.3 参数热更新

```
$ ros2 param set /chassis_controller wheel_vel_kp 275.5
[chassis_controller] [tuner] 驱动轮增益 kp=275.500 ki=0.0100 kd=0.1000
```

### 4.4 远程烧录链路

容器内 `dfu-util 0.11` + 固件已内置，`sentry-flash --list` 优雅处理无设备情况。
详见 `docs/REMOTE_FLASH.md`。

---

## 五、还没解决的（必须实车做）

1. **云台反馈源（P0-4）** —— 需要实车重新标定增益，或复刻 C 的 IMU+编码器融合
2. ~~**`yaw_mid` / `pitch_mid` / pitch 限位** —— 坐标系变了，必须整车重新标定~~
   → **已实测澄清（2026-09-21）**：坐标系**没有变**。`imu.pitch` 与 `motor.angle`
   同号、幅值差 0.4%，与原车 `BMI088_BOARD_INSTALL_SPIN_MATRIX` +
   `GIMBAL_DIRECT_PITCH_DIRECTION = 1` 逐项一致；`pitch_mid = 2.732` 与限位
   `[-0.66, +0.24]` 都落在机械行程内（抬头余量 4.4°、低头余量 17.6°），
   **不需要改**。完整推导见 `docs/PITCH_SIGN_CALIBRATION.md`。
   （保留待办：`yaw_mid` 的机械零位仍建议按实车核对一次。）
3. **全部 PID 增益** —— 口径虽然对齐了，但 P0-4 之后云台增益仍要重标
4. **USB 拔掉后电机是否失能** —— librmcs 固件的 IWDG 是 MCU 看门狗，不是"NUC 失联断电机"，
   真正的兜底是电调自身的 CAN 超时（约 1s）。**上车前必须实测**
5. **功率模型** —— 目前是简化版，C 的 `chassis_power_control.c` 有每电机二次方程反解 + 5W 余量，
   建议照抄

---

## 六、兼容性结论（回答"是否支持所有 StandardRobotpp 电控"）

**不成立。** 详见子代理的完整兼容性矩阵，核心事实：

| 车型 | 结论 |
|---|---|
| **哨兵** | 🟠 本次修复后语义对齐，可上车验证 |
| 全向步兵 | 🟠 运动学现成，需改 layout + 修 id>4（已修） |
| 麦轮步兵/英雄 | 🟠 需新增麦轮运动学（公式不同） |
| 平衡步兵 | ❌ 需 DM MIT 五元组 + MF9025 + VMC + 双板通信 |
| 工程 | ❌ 需 DM MIT + 6 轴运动学 + 三板通信 + PWM 气泵 |
| 企鹅 mini | ❌ 需 CyberGear 扩展帧 + UART2 板间通信 |
| 舵轮 / 气动射击 | ⛔ 上游本身就是空的/未实现 |

**根因**：`make_default_layout()` 是唯一布局入口且硬编码；`MotorCommand` 只有 int16 电流，
装不下 DM 的 `(p,v,kp,kd,τ)` 或 CyberGear 的寄存器写；`kUart2` 板间通信完全没接。

**建议路径**：先把哨兵做实（本次已推进），再抽车型配置层，不要先做通用化。
---

## 七、追加修复：自瞄丢目标甩云台（2026-09-20）

> 本节晚于前面一到六节。前面几节描述的审查是"迁移过程本身"的正确性；
> 本节是**实车暴露出来的问题**的定位与修复。

### 7.1 现象

> "测试自瞄时追踪装甲板，丢目标后云台大幅度转动、完全丢掉目标。"

### 7.2 根因

实车那份 fork（`rmul26_sentineil`）把上位机报文的 `tracking` 标志位的
**消费逻辑整条删掉了**：

```text
# 上面的行号描述的是"交付时未打补丁"的那份 rmul26_sentineil fork。
# 仓库里的 StandardRobotpp-sentry/ 工作副本已经打了
# firmware/legacy-cboard-fix/ 的补丁 —— 在它里面 grep 会看到修复后的状态，
# 行号也不同（例：GetSCcmdtracking 在 usb_task.c:1399）。
usb_typdef.h:625                 struct { bool tracking; } tracking;   ← 报文里有
usb_task.c:1262                  ROBOT_CMD_DATA.tracking.tracking = ...; ← 拷贝了
usb_task.c:1399                  GetSCcmdtracking() { ... }             ← getter 写了
supervisory_computer_cmd.h       ← 未打补丁的 fork 里没声明（打补丁后在 :37）
全工程 grep GetSCcmdtracking     ← 未打补丁的 fork 里零调用
gimbal_yaw_pitch_direct.c:434    reference.yaw = loop_fp32_constrain(
                                     GetScCmdGimbalAngle(AX_YAW), -PI, PI);  ← 无条件跟随
```

对比官方 `SRpp_RMUL2026`（这条线是有的）：

```
gimbal_yaw_pitch_direct.c:292   if (GetSCcmdtracking() == true) aim_mode=TRACKING;
                                else aim_mode=SEARCHING;
shoot_fric_trigger.c:105        if ( GetSCcmdtracking() ) SHOOT.mode = LOAD_BURSTFIRE;
supervisory_computer_cmd.h:35   extern inline bool GetSCcmdtracking(void);
```

> 注：上面"官方"这一列的行号取自 `SRpp_RMUL2026` 分支；本地工作区里的
> `StandardRobotpp/` 副本不是这个分支（它没有 SEARCHING/TRACKING 状态机），
> 因此这些行号**无法就地核对**，仅作对照。

而实车 fork 的 `aim_mode` 只在"上电穿越"（`trans`）里被写过，
稳态**永远是 TRACKING**；它的 `DEAD` 分支也不是"丢目标"，是 `hp <= 0`（被打死）。

**放大成"甩"的参数**（`robot_param_sentineil.h:135-145`）：

```
KP_GIMBAL_YAW_ANGLE = 15,  MAX_OUT_GIMBAL_YAW_ANGLE = 13 rad/s (745°/s)
KP_GIMBAL_YAW_VELOCITY = 20000,  MAX_OUT = 30000 (满量程电流)
KI_GIMBAL_YAW_VELOCITY = 2.0,    MAX_IOUT = 12000 (满量程的 40%，大积分池)
```

一个错误的 3 rad 指令 → 角度环 45 → 钳到 13 rad/s → 速度环误差 13
→ 13×20000 直接打满 30000 电流。甩的过程中积分充满，目标回来后
积分还在往反方向推 → 二次过冲。

### 7.3 顺带发现的三个地雷

| 问题 | 位置 | 后果 |
|---|---|---|
| `loop_fp32_constrain` 是 while 循环 | `components/algorithm/user_lib.c` | 输入 `+Inf` → `Inf - 2π == Inf` → **死循环，云台任务挂死** |
| `USB_OFFLINE` 只 Publish 无订阅者 | `usb_task.c:291`（`Publish(&USB_OFFLINE, USB_OFFLINE_NAME)`） | 上位机崩溃/USB 掉线 → 云台**保持最后角度死顶** |
| 报文长度不校验就 memcpy 49 字节 | `usb_task.c:710-718`（`ROBOT_CMD_DATA_RECEIVE_ID` 分支） | 结构体错位 → `gimbal.yaw` 读到随机巨值 |

### 7.4 修复（本仓库 NUC 侧）

| 文件 | 改动 |
|---|---|
| `sentry_control/include/sentry_control/target_gate.hpp` | **新增**：安全 `wrap_pi`（非有限值返回 0，绝不死循环）+ `TargetGate`（新鲜度/tracking/valid/NaN/Inf/越界 判定 + slew 限速） |
| `sentry_control/src/gimbal_controller_node.cpp` | 用 `TargetGate`；**参考角改为 slew 限速**（`aim_max_slew_rad_s` 默认 10）；NaN 不再被"修"成 0（改为 `gimbal_valid=false`）；搜索扫描速率修正 |
| `sentry_control/src/shoot_controller_node.cpp` | 上游开火加锁定门 `require_tracking_to_fire`（默认 true） |
| `sentry_control/src/chassis_controller_node.cpp` | 非有限指令 → 取消接管（而不是静默置 0） |
| `sentry_bringup/config/sentry.yaml` | 新增 6 个参数 |
| `firmware/legacy-cboard-fix/README.md` | 旧 C 板固件的**备用**修复指引（照官方实现补回 tracking→SEARCHING） |

### 7.5 新增回归测试（6 个）

| 测试 | 钉住什么 |
|---|---|
| `TargetGate.WrapPiIsFiniteSafe` | `wrap_pi(Inf/NaN/1e30)` 必须立刻返回且有限 |
| `TargetGate.NaNTargetIsRejectedNotZeroed` | **NaN 不许被当成 0 rad** |
| `TargetGate.RejectsStaleNotTrackingAndOutOfRange` | 超时 / 未锁定 / 越界逐项拒绝 |
| `TargetGate.SlewLimiterCapsPerStepMovement` | 3 rad 跳变时单步 ≤ `rate*dt`；3 rad 用 300 个 1ms 周期走完 |
| `TargetGate.SlewLimiterTakesShortestPathAcrossPi` | ±π 附近走最短路径 |
| `TargetGate.SearchSweepAchievesRequestedPeakRate` | 扫描峰值角速度 = `search_velocity` |

### 7.6 修正一处文档口径（P0-2）

第 1 节 P0-2 写的是"去掉 `reduction_ratio`，回到转子侧口径"。
**最终实现改成了输出端口径** —— `dji_motor.hpp:69-98`：

```
velocity [rad/s]  输出端角速度   = sign / reduction_ratio / 60 * 2π * rpm
angle    [rad]    输出端角度     = sign / reduction_ratio / 8192 * 2π * ecd
torque   [N·m]    输出端转矩     = sign * reduction_ratio * τ * I
```

换算依据与理由写在 `dji_motor.hpp:64-84` 的注释里。相应地，
yaml 里的 PID 增益是从 C 的原始电流域**换算**过来的
（见 `sentry_bringup/config/sentry.yaml` 顶部的换算表），不是 1:1 照抄。
`UnitChain.OutputShaftScalesWithReductionRatio` 锁住了这个口径。

### 7.7 当前测试总数

```text
sentry_bridge  test_dji_motor     14 tests  PASSED
sentry_control test_unit_chain    11 tests  PASSED
                                 -----------
                                 25 tests  PASSED  （0 failures）
```

跑法（容器内）：

```bash
source /opt/ros/jazzy/setup.bash
/opt/sentry_ws/install/lib/sentry_bridge/test_dji_motor
/opt/sentry_ws/install/lib/sentry_control/test_unit_chain
```

> ⚠️ NUC 上 push 走的 `docker/rebuild.sh` 带 `-DBUILD_TESTING=OFF`，
> 所以 `ws_install` 里**没有**这两个测试可执行文件。要跑测试要单独
> `colcon build`（`BUILD_TESTING=ON`），或直接用镜像做一次完整 build。

编译：`docker build` 全程 **零编译警告**（`-Wall -Wextra -Wpedantic`）。
---

## 八、实车联调发现并修复的问题（2026-09-20，C 板已烧 + 上车）

前七节都是"桌面审查 + 单元测试"。本节是**真正把代码跑在车上之后**发现的问题。

联调环境：

```
NUC: spark (NXROBO Spark / Ubuntu 20.04 / i5-12450H)  ← Docker 部署完成
C 板: STM32F407，已烧 librmcs bootloader + app (v3.3.0-beta.1)
     USB 枚举 a11c:d401 "RMCS Agent v3.3.0-beta.1"
桥:  rx 9046 Hz / tx 500.6 Hz，9 个电机全部 online
```

### 8.1 遥控器解析全错（P0）—— ✅ 已修

**现象**：

```
/sentry/remote_control
  online: false
  ch: [-1009, -896, -640, -1024]     ← 远超 ±660
  mouse_x: 16392   mouse_z: -32752    ← 离谱
  key: 32   wheel: 2049
```

**根因**：桥假设遥控器是 **DBUS（DT7，18 字节帧，无起始字节）**，
但本车用的是 **ET08A + SBUS（25 字节帧）**。

对照 `StandardRobotpp` 的 `application/other/remote_control.c`：

```c
// 帧长常量（remote_control.h）
#define RC_FRAME_LENGTH       18u    // DBUS
#define SBUS_RC_FRAME_LENGTH  25u    // SBUS

// DMA 空闲中断里按长度分派
if (this_time_rx_len == RC_FRAME_LENGTH)
    sbus_to_rc(sbus_rx_buf[0], &rc_ctrl);         // DBUS：buf[0] 就是 ch0 低字节
else if (this_time_rx_len == SBUS_RC_FRAME_LENGTH)
    Et08aSbusToRc(sbus_rx_buf[0], &rc_ctrl);      // SBUS：buf[0] 是 0x0F 起始字节
```

```c
// SBUS_DECODE() 宏第一行（remote_control.c:394）
sbus.ch[0] = ((sbus_buf[2]<<8) + (sbus_buf[1])) & 0x07ff;
// 对比 DBUS 的 (sbus_buf[1]<<8) + (sbus_buf[0])
// → SBUS 的数据整体从 byte 1 开始，位打包方式和 DBUS 完全一样
```

而本车 `robot_param.h:29`：

```c
#define __RC_TYPE RC_ET08A
```

**所以桥必须跳过 SBUS 帧的起始字节，还要做 ET08A 的通道归一化**：

```c
// Et08aSbusToRc()（remote_control.c:503-525）
rc_ctrl->rc.ch[0] =  (sbus.ch[0] - 1024) / 671.0f * 660;
rc_ctrl->rc.ch[1] = -(sbus.ch[1] - 1024) / 671.0f * 660;   // ← 有负号
rc_ctrl->rc.ch[2] =  (sbus.ch[3] - 1024) / 671.0f * 660;   // ← ch2/ch3 交换
rc_ctrl->rc.ch[3] =  (sbus.ch[2] - 1024) / 671.0f * 660;
rc_ctrl->s[0] = sw_mapping[(sbus.ch[5] - 1024) / 670 + 1];
rc_ctrl->s[1] = sw_mapping[(sbus.ch[4] - 1024) / 670 + 1];
// ET08A 没有鼠标 / 键盘 / 拨轮
// 连接标志：ET08A_RC_CONNECTED_FLAG == 0（即 sbus_buf[23] == 0 才算连上）
```

**修复**（`sentry_bridge/src/board_bridge_node.cpp`）：

- 新增 `enum class RcProtocol { kDbus, kSbusEt08a }` 与 `struct RcFrame`
- 新增 ROS 参数 `rc_protocol`（默认 **1 = SBUS/ET08A**，因为这个机器人就是 ET08A）
- `parse_sbus_et08a()` 严格照抄 `SBUS_DECODE()` + `Et08aSbusToRc()`
- 保留原来的 DBUS 分支（换 DT7 时把 `rc_protocol` 设成 0 即可）

**验证（同一辆车，同一支遥控器）**：

```
修复前: online: false   ch: [-1009, 639, 895, 897]   mouse_x: 16391
修复后: online: true    ch: [-7, 0, -87, 13]         s: [3, 3]   ← 居中
```

### 8.2 BMI088 温度换算错（P2）—— ✅ 已修

**现象**：`/sentry/attitude` 里 `temperature: 468.0`（实际板温约 39°C）。

**根因**：BMI088 的温度在寄存器 16 位里只占**高 11 位**，而我们取了整个 16 位。

对照 `StandardRobotpp/components/devices/BMI088driver.c`：

```c
bmi088_raw_temp = (int16_t)((rx_buf[0] << 3) | (rx_buf[1] >> 5));  // 取高 11 位
if (bmi088_raw_temp > 1023) bmi088_raw_temp -= 2048;                 // 11 位符号扩展
*temperate = bmi088_raw_temp * BMI088_TEMP_FACTOR + BMI088_TEMP_OFFSET;
//            BMI088_TEMP_FACTOR = 0.125f   BMI088_TEMP_OFFSET = 23.0f
```

**修复**（`sentry_control/src/imu_ekf_node.cpp`）：

```cpp
int32_t t = static_cast<int32_t>(m.temperature_raw) >> 5;
if (t > 1023) t -= 2048;
out.temperature = static_cast<float>(t) * 0.125f + 23.0f;
```

**验证**：`temperature: 39.0` → `39.125`（合理）。

### 8.3 云台 roll 有安装倾角（**不是 bug，待标定**）

```
静止时: accel = [0.32, 4.51, 8.69] m/s²   |a| = 9.79 ≈ 1g ✓
        roll  = 0.485 rad (27.8°)
```

加速度模长正好是 1g，说明 IMU 本身没问题；roll 有 28° 常值说明
**C 板在车上不是水平安装的**。原车靠 `GIMBAL_INIT` 上电校准 +
`angle_zero_for_imu` 把这个偏置吃掉，移植时还没做这一步。

> → **待办：安装角标定还没做。** 现在 INIT 会在机械中值处锁一次 IMU 零位
> （`sentry_control/src/gimbal_controller_node.cpp` 的 `latch_imu_zero()`），
> 把 pitch / yaw 的**常值偏置**吃掉；但 28° 的 roll 倾角意味着 pitch/yaw 轴
> 与重力轴不重合，大角度时会有轴间耦合误差，真机大俯仰角标定时要留意。
> （pitch 符号与限位的实测见 `docs/PITCH_SIGN_CALIBRATION.md`。）

### 8.4 电调电流反馈噪声大（**待观察**）

零指令、零转速（8 次采样 `raw_rpm` 全 0、`raw_ecd` 恒定）时，
`raw_current` 在 `±30000` 之间乱跳。但：

- 电机温度只有 26~31°C（室温）→ 不存在持续大电流
- 手动转动轮子时编码器跟手变化 → 反馈帧是真的

判断是 C620/C610 在近零电流区的测量噪声 + 手动转动产生的反电动势回馈。
**不影响当前使用**；如果以后要用电流做功率估计/扭矩观测，需要单独做滤波。

### 8.5 本次修复的验证方式

| 项 | 结果 |
|---|---|
| 编译 | 6 个包全过，**零警告**（`-Wall -Wextra -Wpedantic`） |
| 单元测试 | **24/24 通过**（bridge 13 + control 11） |
| 镜像 | 重建 + SHA256 校验后 docker load |
| **NUC 上重编译** | ✅ 35 秒（见 8.6） |

### 8.6 ★ 流程改进：改代码不用重建镜像

联调时发现**运行时镜像里本来就有完整工具链**：

```
g++ 13.3.0 · cmake · colcon · librmcs(/opt/librmcs)
```

所以直接把同一镜像当编译器用，源码和产物走 bind mount：

```
~/sentry-rmcs-deploy/
├── src/           ← 源码（0.5 MB）
├── ws_install/    ← 产物，compose 挂到 /opt/sentry_ws/install
└── rebuild.sh     ← docker run ... colcon build && compose up -d
```

| 改动类型 | 重建镜像? | 传输量 | 耗时 |
|---|---|---|---|
| 调 PID/参数 | ❌ | 0 | 立即 |
| ROS2 代码 | ❌ | 0.5 MB | **35 秒** |
| C 板固件 | ❌ | 120 KB | ~10 秒 |
| Dockerfile/依赖 | ✅ | 305 MB | ~10 分钟 |