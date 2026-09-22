# 架构与迁移设计

## 1. 为什么要做这件事

现在哨兵的控制逻辑全压在一块 STM32F407 上：

- 底盘 PID、云台双环 PID、射击闭环、功率控制、热量管理、姿态解算、UI 绘制
- 好处是实时性确定、不依赖上位机
- 代价是**算法上限被锁死**：想上 MPC / ADRC / 系统辨识，算力不够；
  想改一个参数要重新编译烧录；想调试得靠上位机看波形

RMCS 的路线反过来：**把业务逻辑放到 NUC 的 Linux 上**，C 板只做总线搬运。

| | 现在（StandardRobotpp） | 迁移后（RMCS 路线） |
|---|---|---|
| 控制在哪 | STM32 | NUC (Ubuntu + ROS2) |
| 迭代方式 | 改代码 → Keil 编译 → 烧录 | 改代码 → colcon build → 重跑容器 |
| 算法上限 | MCU 算力 | x86 随便用 |
| 调试 | 上位机看波形 | ros2 topic / rqt / rosbag / rviz |
| 实时性 | FreeRTOS 硬实时 | Linux + 实时优先级（需要调优） |
| 板子角色 | 控制 + 采集 | **纯数据管道** |

---

## 2. 分层设计

```
┌───────────────────────────────────────────────────────────────┐
│ 应用层      auto_aim / navigation / decision                  │
│             （复用你们已有的 sentry_ws）                       │
├───────────────────────────────────────────────────────────────┤
│ 控制层      chassis_ctrl / gimbal_ctrl / shoot_ctrl           │
│             power_ctrl / heat_ctrl / referee                  │
│             —— 这一层就是原来 C 板上的那些 .c 文件              │
├───────────────────────────────────────────────────────────────┤
│ 状态层      imu_ekf（姿态解算，从 IMU_solve.c 移植）           │
├───────────────────────────────────────────────────────────────┤
│ 硬件层      sentry_bridge                                     │
│             librmcs <-> ROS2 话题，只搬运不计算                │
├───────────────────────────────────────────────────────────────┤
│ 传输层      librmcs Host SDK（USB Bulk 协议）                  │
├───────────────────────────────────────────────────────────────┤
│ C 板        librmcs c_board 固件                              │
│             CAN / UART / SPI / GPIO / 时间戳 / 看门狗          │
└───────────────────────────────────────────────────────────────┘
```

### 接口契约（关键）

**硬件层向上只暴露两件事：**

1. `/sentry/motors` —— 每个电机的 `angle[rad] / velocity[rad/s] / torque[N·m] / temperature`
2. `/sentry/chassis/motor_commands`、`/sentry/gimbal/motor_commands`、
   `/sentry/shoot/motor_commands` —— 每个电机的目标 `torque[N·m]`
   （三个控制器各发一路，bridge 同时订阅三路；**没有**单独的 `/sentry/motor_commands`）

**转矩常数、减速比、编码器零点全部封在 `sentry_bridge` 内部。**
控制层永远不碰 CAN 原始电流值。这样换电机（M3508 → M2006 → 达妙）
只需要改 `dji_motor.hpp` 和 `make_default_layout()`，控制层一行都不用动。

**IMU 只上传原始值**（int16 + 时间戳），姿态解算放 NUC。
这和 RMCS 的做法一致（RMCS 的 BMI088 原始数据也是直传上位机）。

---

## 3. 时间同步

librmcs 的 IMU 数据带**板端时间戳**（单位 0.25 µs）：

```cpp
struct ImuAccelerometerDataView {
    int16_t x, y, z;
    uint32_t timestamp_quarter_us;
};
```

自瞄要做弹道预测，必须知道"这一帧 IMU 是什么时候采的"。
所以 `imu_ekf` 应该用板端时间戳做积分，而不是用 ROS 的接收时间。

CAN 电机反馈**没有**板端时间戳（CAN 帧本身不带），
只能近似用接收时刻，误差在 1 个 USB 帧周期（约 1 ms）量级。

---

## 4. USB 带宽与频率

C 板是 USB 2.0 **Full Speed**（12 Mbps，实际 Bulk 吞吐约 1 MB/s）。

哨兵一个控制周期（1 kHz）的流量：

| 方向 | 内容 | 字节 |
|---|---|---|
| 上行 | 9 个电机反馈帧（8 字节数据 + CAN ID） | ~90 |
| 上行 | BMI088 gyro | ~22 |
| 上行 | BMI088 accel | ~22 |
| 上行 | DBUS 18 字节 | ~30 |
| 下行 | 3 个控制帧 | ~40 |
| **合计** | | **~204 B/ms ≈ 204 KB/s** |

占 USB FS 带宽约 20%，**余量充足**。

但要**避免"发完等回"的往返延迟**：控制周期应该流水线化——
本周期用上一周期收到的最新反馈算控制量并下发，不要在周期内同步等回包。

---

## 5. 迁移对照表

| 原 C 板文件 | 行数 | 迁移到 | 说明 |
|---|---|---|---|
| `application/chassis/chassis_omni.c` | ~600 | `sentry_control/src/chassis_controller_node.cpp` | 全向轮解算 + 速度环 + 小陀螺 |
| `application/chassis/chassis_power_control.c` | ~200 | 同上（`estimate_power()`） | 功率限制（简化版，超电未接） |
| `application/gimbal/gimbal_yaw_pitch_direct.c` | ~800 | `sentry_control/src/gimbal_controller_node.cpp` | yaw/pitch 角度环 + 角速度环 + 搜索/跟踪 |
| `application/shoot/shoot_fric_trigger.c` | ~500 | `sentry_control/src/shoot_controller_node.cpp` | 摩擦轮 + 拨弹 + 防堵转（含反转脱困） |
| `application/IMU/IMU_solve.c` | ~500 | `sentry_control/src/imu_ekf_node.cpp` | 四元数 EKF + 零飘补偿 |
| `application/referee/referee.c` | ~350 | `sentry_referee/src/referee_node.cpp` | 裁判系统解析 |
| `Src/RM_Cilent_UI.c` | 669 | `sentry_referee/src/sentry_ui_node.cpp` | 选手端 UI 绘制（发到裁判串口） |
| `Src/user_task.c` | 180 | 同上（`draw_static()` / `update_indicators()`） | UI 任务（准心/刻度/状态指示） |
| `application/communication/usb_task.c` | ~1200 | **废弃** | 由 librmcs 取代 |
| `application/robot_cmd/CAN_*.c` | ~1500 | **废弃** | 由 librmcs + `dji_motor.hpp` 取代 |
| `application/assist/data_exchange.c` | 100 | **废弃** | 改用 ROS2 话题 |
| `Src/freertos.c` | — | **废弃** | C 板不再跑 RTOS |

### 参数对照

原 `robot_param_sentineil.h` 里的参数，迁移后分成两处：

- **电机/机械参数** → `sentry_bridge/src/board_bridge_node.cpp` 的 `make_default_layout()`
  （减速比、反向、编码器零点）
- **控制参数** → `sentry_bringup/config/sentry.yaml`
  （PID 增益、限幅、速度上限、云台限位、发射频率）

这样调参不用重新编译，改 yaml 重启节点即可。

---

## 6. 分阶段落地

| 阶段 | 内容 | 验收 |
|---|---|---|
| **P0** | Docker 环境 + C 板固件 | NUC 上 `load && up` 成功；`lsusb` 看到 C 板 |
| **P1** | `sentry_bridge` 打通 | `ros2 topic echo /sentry/motors` 有数据；能发转矩让电机转 |
| **P2** | 底盘 + 云台控制 | 车能跑、云台能跟手 |
| **P3** | 射击 + 功率 + 热量 | 能打弹、不超功率 |
| **P4** | `imu_ekf` + 裁判系统 | 姿态稳、图传上能看到 UI |
| **P5** | 接入 `sentry_ws` | 全自动哨兵 |

**P0/P1 不依赖任何控制逻辑**，可以立刻做，风险最低。

---

## 7. 已知风险

| 风险 | 影响 | 缓解 |
|---|---|---|
| Linux 非硬实时 | 控制周期抖动 | 调 `rtprio` / CPU 隔离 / `PREEMPT_RT` 内核；executor 里加延迟统计 |
| USB 掉线 | 整车失控 | C 板看门狗 + NUC 侧心跳超时 → 电机转矩归零 |
| NUC 崩溃 | 整车失控 | 同上；建议保留一个"遥控器直控"的降级路径 |
| GPL-3.0 传染 | 不能闭源 | 要么全开源，要么换掉 librmcs（接口契约见本文第 2 节） |
| librmcs 仍是 beta | API 可能变 | 锁定 v3.3.0b1（tag `v3.3.0b1`），升级前先看 changelog |
## 台架底盘测试开关（仅调试）

`chassis_controller` 新增：

```yaml
bench_no_rc: false
bench_sw_sc: 1
```

`bench_no_rc=true` 时，遥控器离线也把 SC 当作上档，允许 `/sentry/command` 的
`take_over=true` 指令进入 `MODE_AUTO`。**默认 false，交付/实车必须关闭。**
该开关只影响底盘状态机，不启动 `shoot_controller`，不会给拨弹盘发布任何帧。

2026-09-22 低速验证：`vx=0.10 m/s` 脉冲，实测车体 `vx` 中位 0.086 m/s、
四轮反馈全部有效、功率约 13 W；`/sentry/shoot/motor_commands` 的发布者为 0。

### 底盘运动学台架验证（低速）

2026-09-22 使用 `tools/chassis_kinematics_test.py`，`max_wheel_torque=0.5 N·m`：

| 指令 | 实测均值 | 四轮反馈 |
|---|---:|---|
| `vx=0.10 m/s` | `0.086 m/s` | 全部有效 |
| `vy=0.10 m/s` | `0.082 m/s` | 全部有效 |
| `wz=0.35 rad/s` | `0.328 rad/s` | 全部有效 |

全程只启用 `bridge,imu,chassis`，没有启动 `shoot`；`/sentry/shoot/motor_commands`
发布者为 0，拨弹盘没有收到任何非零命令。

### 底盘静止噪声修复（2026-09-22）

现象：IDLE 静止时 2 号轮速反馈有约 `-0.083 rad/s` 的编码器量化噪声，速度环积分持续把它当成“轮子在转”，
输出一路顶到 `+0.5 N·m`，造成单轮嗡嗡抖动。

修复：新增 `wheel_standstill_deadband: 0.20 rad/s`。当目标轮速≈0 且实测轮速落在死区内时，
清零该轮 PID 积分并输出 0；真正有速度反馈时仍正常闭环刹车。

实测 6 秒 IDLE：

- 四轮速度噪声 max `0.0018 rad/s`
- `/sentry/chassis/motor_commands` 全部为 `0.0 N·m`

### 底盘“单轮突然加速”防护

现象：从 IDLE 切到 AUTO 或测试脉冲切换时，个别轮会突然窜一下。根因链：

1. 速度环积分在上一段运动中积累；模式切换时原代码不 reset；
2. 零速编码器噪声可能让积分继续积累；
3. PID 输出从 0 直接跳到力矩限幅值，形成明显加速度阶跃。

修复：

- `mode` 发生任何变化时，四轮 PID 全部 `reset()`，上一拍力矩清零；
- 新增 `max_wheel_torque_slew_nm_s: 5.0`，下发前力矩按斜率限幅，
  0.5 N·m 约 0.1s 爬到；
- 保留 `wheel_standstill_deadband: 0.20`，静止时不追编码器噪声。

这三项只改底盘控制，不启动/不发布任何 shoot 电机命令。

### Yaw 堵转现场判据（2026-09-22）

自瞄 ARM 后“瞄着不动”时抓取：

- `/sentry/gimbal/motor_commands`：Yaw `+0.5 N·m`（命令有效，不是 NaN）；
- `/sentry/motors`：Yaw 原始电流约 `4816`、等效输出力矩约 `0.36 N·m`；
- Yaw `velocity=0`，电机角度 1 秒仅变化约 0.03 rad。

因此控制器和 CAN 下发链路都在工作，电机确实在出力，但机械轴没有转动；应先检查 Yaw 机械限位、
线缆、同步带/齿轮和转台干涉，而不是继续改自瞄 PID。
