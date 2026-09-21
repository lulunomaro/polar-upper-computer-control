# 迁移对照表：C 板 → ROS2 上位机

本文回答一个问题：**原来 C 板上的每一段逻辑，现在跑到哪里去了？**

---

## 1. 逐文件对照

原仓库：`gitee.com/SMBU-POLARBEAR/StandardRobotpp` 的 `RMUL2026` 分支
（实车基线另参考 `y19zhc/rmul26_-sentineil` 的调参）

| 原文件 | 行数 | 现在的位置 | 迁移方式 |
|---|---|---|---|
| `application/chassis/chassis_omni.c` | ~600 | `sentry_control/src/chassis_controller_node.cpp` | **照搬公式**：逆运动学逐字抄，速度环改参数化 PID |
| `application/chassis/chassis_power_control.c` | ~200 | 同上（`estimate_power()`） | 模型参数照搬，实现简化 |
| `application/gimbal/gimbal_yaw_pitch_direct.c` | ~800 | `sentry_control/src/gimbal_controller_node.cpp` | **双环结构保留**，模式机保留，搜索模式保留 |
| `application/shoot/shoot_fric_trigger.c` | ~500 | `sentry_control/src/shoot_controller_node.cpp` | 模式机 + 防堵转状态机照搬，时间参数照抄 |
| `application/IMU/IMU_solve.c` | ~500 | `sentry_control/src/imu_ekf_node.cpp` | **重写为四元数 EKF**（状态 7 维，结构等价） |
| `application/referee/referee.c` | ~350 | `sentry_referee/src/referee_node.cpp` | 重写为流式解帧 + 结构体发布 |
| `Src/RM_Cilent_UI.c` | 669 | `sentry_referee/src/sentry_ui_node.cpp` | 图形数据结构照搬，绘制内容照搬 |
| `Src/user_task.c` | 180 | 同上（`draw_static()` / `update_indicators()`） | 静态层一次画，动态层按状态变色 |
| `application/communication/usb_task.c` | ~1200 | **废弃** | 由 librmcs 取代 |
| `application/robot_cmd/CAN_*.c` | ~1500 | **废弃** | 由 librmcs + `sentry_bridge/dji_motor.hpp` 取代 |
| `application/assist/data_exchange.c` | ~100 | **废弃** | 改用 ROS2 话题 |
| `Src/freertos.c` | — | **废弃** | C 板不再跑 RTOS |
| `application/robot_param_sentineil.h` | 249 | `sentry_bringup/config/sentry.yaml` | 拆成"几何"和"控制参数"两部分 |

---

## 2. 参数去向

原 `robot_param_sentineil.h` 里的宏，现在在哪：

| 原宏 | 现在 | 值 |
|---|---|---|
| `CHASSIS_TYPE` 等类型宏 | **不需要了** | 布局写在 `board_bridge_node.cpp` |
| `WHEEL_RADIUS` | `chassis_controller.wheel_radius` | 0.08 |
| `WHEEL_CENTER_DISTANCE` | `chassis_controller.wheel_center_distance` | 0.295 |
| `WHEEL_*_RATIO` | `chassis_controller.reduction_ratio` | 14.0 |
| `CHASSIS_RC_DEADLINE` | `chassis_controller.rc_deadband` | 20.0 |
| `CHASSIS_RC_MAX_SPEED` | `chassis_controller.rc_max_speed` | 3.0 |
| `KP_OMNI_VEL` / `KI` / `KD` | `chassis_controller.wheel_vel_kp/ki/kd` | 200 / 0.01 / 0.1 |
| `MAX_OUT_OMNI_VEL` | `chassis_controller.wheel_vel_max_out` | 16000 |
| `KP_CHASSIS_FOLLOW_GIMBAL` | `chassis_controller.follow_kp` | 7.0 |
| `GIMBAL_DIRECT_YAW_MID` | `gimbal_controller.yaw_mid` | **-0.500** |
| `GIMBAL_DIRECT_PITCH_MID` | `gimbal_controller.pitch_mid` | 2.732 |
| `GIMBAL_UPPER/LOWER_LIMIT_PITCH` | `gimbal_controller.pitch_upper/lower_limit` | 0.24 / -0.66 |
| `KP_GIMBAL_YAW_ANGLE` 等 4 组 PID | `gimbal_controller.{yaw,pitch}_{angle,velocity}_*` | 见 yaml |
| `SEARCHING_RATE` | `gimbal_controller.search_velocity` / `search_range` / `search_hold_sec` | 0.5 rad/s / 0.9 rad / 1.0 s |
| `SEARCHING_HOLD_TIME` | 同上（`search_hold_sec`） | 1.0 |
| `FRIC_*_SPEED` | `shoot_controller.friction_{l,r}_speed` | ∓655 |
| `TRIGGER_SPEED` | `shoot_controller.trigger_speed` | 690 |
| `BLOCK_TIME` / `REVERSE_TIME` / `REVERSE_SPEED` | `shoot_controller.block_time_ms` / `reverse_time_ms` / `trigger_speed_reverse` | 170 / 110 / -280 |
| `FRIC_SPEED_PID_*` | `shoot_controller.friction_*` | 630 / 0.08 / 4.3 |
| `TRIGGER_SPEED_PID_*` | `shoot_controller.trigger_*` | 320 / 0.3 / 0.5 |
| `SHOOT_HEAT_REMAIN_VALUE` | `shoot_controller.heat_reserved` | 75 |
| `__GYRO_BIAS_YAW` | `imu_ekf.gyro_bias_yaw` | -0.000586855 |

**一个关键差别**：原来改参数要重新编译 + 烧录；现在改 `sentry.yaml` 重启节点即可。

> ⚠️ 但「改 yaml 生效」有个前提：**参数名 / 节点名必须逐字对得上**，
> 否则节点会用代码里的 `declare_parameter` 默认值继续跑，**不报任何错**。
> 几处"代码默认比 yaml 宽松"的参数（`max_gimbal_torque`、`yaw/pitch_velocity_max_out`）
> 详见 `config/sentry.yaml` 的注释和 `SAFETY_BRINGUP.md` 第 0 节。
> pitch 的符号与限位实测记录见 `PITCH_SIGN_CALIBRATION.md`。

---

## 3. 数据流对照

### 原来（全在 C 板内）

```
DBUS ──> remote_control.c ──> gimbal_task / chassis_task / shoot_task
BMI088 ──> IMU_solve.c ──> INS.angle ──> 上面三个 task
电机 CAN 反馈 ──> CAN_receive.c ──> 三个 task
上位机 ──USB──> usb_task.c ──> ROBOT_CMD_DATA ──> 三个 task
裁判系统 ──USART──> referee.c ──> shoot_task（热量）+ RM_Cilent_UI
```

### 现在（全在 NUC）

```
DBUS ──librmcs──> /sentry/remote_control ─┬─> chassis_controller
                                          ├─> gimbal_controller
                                          └─> shoot_controller

BMI088 ──librmcs──> /sentry/imu ──> imu_ekf ──> /sentry/attitude ─┬─> chassis
                                                                  └─> gimbal

电机 CAN ──librmcs──> /sentry/motors ──┬─> chassis_controller
                                      ├─> gimbal_controller
                                      └─> shoot_controller

chassis_controller ──> /sentry/chassis/motor_commands ──┐
gimbal_controller  ──> /sentry/gimbal/motor_commands  ──┼─librmcs─> 电机
shoot_controller   ──> /sentry/shoot/motor_commands   ──┘

裁判系统 ──librmcs──> /sentry/referee/rx ──> referee ──> /sentry/referee/status
                                                  │
                                     sentry_ui ────┴──> /sentry/referee/tx ──> 裁判系统
```

---

## 4. 特意保留的设计

### 4.1 PID 的输出口径是转矩（N·m）

`MotorCommand.control_torque` 是 **输出端转矩（N·m，float64）**，不是 CAN 原始电流。
raw ↔ SI 的换算（转矩常数、减速比、编码器零点）全部封在
`sentry_bridge/include/sentry_bridge/dji_motor.hpp` 里，控制器不碰 CAN 语义。
消息定义 `sentry_msgs/msg/MotorCommand.msg` 里也写明了这一点。

好处是"反馈输出侧 / 设定转子侧"这种口径错配**从结构上不可能再发生** ——
迁移初期正是因为这个差 14 倍（`VERIFICATION.md` 的 P0-2）。

代价：原车按"原始电流"调出来的增益**不能 1:1 照抄**，要按
`Kp_torque = Kp_raw * ratio * torque_per_raw` 换算。换算表和逐项数值见
`RMCS_ALIGNMENT.md` 第三节，`config/sentry.yaml` 顶部也有完整对照。
以后再换电机（达妙 / CyberGear）只需要改 `dji_motor.hpp` 的
`kRawCurrentMax` / `kTorqueConstant` 和 `make_default_layout()`。

### 4.2 逆运动学逐字照抄

```cpp
wheel0 = ((-vx + vy)/√2 - L*wz) / R * ratio
wheel1 = ((-vx - vy)/√2 - L*wz) / R * ratio
wheel2 = (( vx - vy)/√2 - L*wz) / R * ratio
wheel3 = (( vx + vy)/√2 - L*wz) / R * ratio
```

这是实车 `ChassisConsole()` 里的原式，一个字没改。**不要"顺手优化"** ——
轮序、方向、wz 符号都是实车验证过的。

### 4.3 模式机优先级照搬

云台：`下档安全 > 掉线 > 上档自瞄 > 中档手动`
射击：`下档安全 > 中档只转摩擦轮 > 上档待发/连发`

### 4.4 防堵转时间参数照抄

`BLOCK_TIME 170ms` / `REVERSE_TIME 110ms` / `REVERSE_SPEED -280`
—— 这组值是从 fork 里抄来的实车调参结果（原 RMUL2026 分支是 1000/1250/-20，
fork 里改成了这组），说明是踩坑换来的。

---

## 5. 和原实现的差异（需要留意）

| 项目 | 原实现 | 现在 | 影响 |
|---|---|---|---|
| 控制周期 | C 板 FreeRTOS 硬实时 2ms | Linux 500Hz（可调 1kHz） | 抖动变大，靠 PID 的 D 项低通缓解 |
| 控制环位置 | 板上，无通信延迟 | 经过 USB 往返 | 有 1-2 个 USB 帧周期的延迟 |
| 姿态解算 | 板上，直接用 SPI 数据 | 上位机，用直传的原始值 | 等价，但时间戳精度受传输影响 |
| 裁判系统 | 板上解析 | 上位机解析 | 等价，多一层串口透传 |
| UI 绘制 | 板上 | 上位机 | 多 1ms 级延迟，视觉上无感 |
| 失联保护 | 遥控器掉线 → 电机归零 | 同样逻辑 + NUC 掉线 → C 板看门狗 | 见下 |

### 失联保护链路

1. **遥控器掉线** → 三个控制器各自检测 `rc_online()` → 输出 0。
   实现细节：控制器订阅到 `online=false` 的单帧**不会立刻**清 arm，
   只在连续 0.3 s 收不到**有效帧**时才判定掉线（避免遥控器偶发丢包直接把云台打进安全态）。
2. **NUC 崩溃/容器挂掉** → C 板收不到下行帧 → **librmcs 固件的看门狗**会处理
3. **USB 掉线** → `sentry_bridge` 的 `/sentry/board_status.connected = false`

> ⚠️ 第 2 条依赖 librmcs 固件的行为，**上车前必须验证**：
> 拔掉 USB，看电机是否在合理时间内失能。这是最重要的安全测试。

---

## 6. 尚未迁移 / 待办

| 项 | 说明 |
|---|---|
| `mechanical_arm_engineer.c` | 哨兵不用机械臂，未迁移 |
| 超电（SuperCap） | `chassis_power_control.c` 里有超电交互，目前只做了基础功率限制 |
| 裁判系统完整字段 | 只解析了决策/UI 用得到的字段，其余的按需补 |
| 底盘小陀螺 UI 联动 | UI 里 `spin_on` 目前写死 false，需要接 `/sentry/chassis/state` |
| 自瞄/导航接入 | `/sentry/command` 话题已定义，等 `sentry_ws` 那边发过来 |