# 与 RMCS 的对齐改造

这一轮改造不是"修 bug"，而是**把会产生那类 bug 的抽象层次换掉**。

改造前我们照抄了 RMCS 的外型（ROS2 + 组件 + YAML），但没照抄它的**接口抽象**，
于是踩了一串 RMCS 不会踩的坑。下面是逐条对齐的结果。

---

## 一、改造前 vs 改造后

| 维度 | 改造前（我们） | 改造后（对齐 RMCS） |
|---|---|---|
| 下行指令口径 | `int16 raw_current`（CAN 原始电流） | **`float64 control_torque`（N·m）** |
| 单位换算在哪 | 散在控制器里 | **只封在 `DjiMotor` 内部** |
| 反馈单位 | 混乱（反馈输出侧、设定转子侧 → 差 14 倍） | **统一输出端 SI**（rad / rad/s / N·m） |
| 限幅依据 | 硬编码 16384 / 25000 | **`max_torque()`**，由电机型号算出 |
| "无效"怎么表达 | `online` bool（上游常忘记判断） | **NaN**（自动传播，忘判也不会错） |
| 板间通信 | 完全没接 | **`/sentry/uart2/rx` `/tx`** |

---

## 二、逐条对齐 RMCS

### 1. 下行改成转矩（根因修复）

**RMCS 的做法**（`rmcs_core/src/hardware/device/dji_motor.hpp`）：

```cpp
raw_current_to_torque_coefficient_ =
    sign * reduction_ratio * torque_constant / raw_current_max * current_max;
// ...
torque_ = raw_current_to_torque_coefficient_ * feedback.current;   // 对上游只暴露 N·m

// 下行：控制器给转矩，设备层转 raw
control_torque = std::clamp(control_torque, -max_torque_, max_torque_);
const double current = std::round(torque_to_raw_current_coefficient_ * control_torque);
```

**我们的改造**：

```cpp
// MotorCommand.msg
uint8  can_bus
uint8  motor_id
float64 control_torque     // N·m（原来是 int16 raw_current）
```

bridge 侧：
```cpp
int16_t cmd = 0;
if (fresh) {
    const double torque = command_torques_[i].load(...);
    if (std::isnan(torque)) {
        any_cmd_nan_ = true;      // NaN → 输出 0
    } else {
        cmd = m.motor.torque_to_raw(torque);   // 内部已按型号限幅
    }
} else {
    any_cmd_timeout_ = true;      // 超时 → 输出 0
}
```

**收益**：控制器再也不用碰 CAN 帧格式、电流量程、减速比、转矩常数。
（控制器仍要指定 `motor_type` + `motor_id` —— 因为 CAN2 上 GM6020 id1/2 与
M3508 id1/2 的 ID 完全相同，必须靠类型区分，见 `MotorCommand.msg` 的注释。）
"反馈输出侧 / 设定转子侧"这种不一致**从结构上不可能发生**。

### 2. 运动学回到输出端口径

`omni.hpp` 去掉了 `reduction_ratio`：

```cpp
// 改造前： ((-vx + vy)/√2 - L·wz) * (reduction_ratio / wheel_radius)   ← 转子侧
// 改造后：
const double inv_r = 1.0 / wheel_radius;
return { ((-vx + vy) / kSqrt2 - lwz) * inv_r, ... };                    // 输出侧 rad/s
```

`reduction_ratio` 现在**只存在于 `DjiMotor` 内部**。

### 3. NaN 约定

**RMCS 的做法**：输出接口用 NaN 初始化，输入是 NaN 就复位，最后在电机层变成 0 电流。

```cpp
register_output("/chassis/left_front_wheel/control_torque", ..., nan_);

if (std::isnan(chassis_control_velocity_->vector[0])) {
    reset_all_controls();
    return;
}

CanPacket8::Quarter generate_command(double control_torque) const {
    if (std::isnan(control_torque)) return CanPacket8::Quarter{0};
    ...
}
```

**我们的改造**：

- **反馈侧**：电机离线时 `/sentry/motors` 的 `angle` / `velocity` / `torque` 输出 **NaN**（不再是 0）
  ```cpp
  if (online) { s.velocity = ...; } else { s.velocity = nan; }
  ```
- **控制器侧**：`m.online && !std::isnan(m.velocity)` 双重检查
- **指令侧**：反馈无效时发 NaN，bridge 收到 NaN → 0 电流

这样**即使某个控制器忘了判断 online，NaN 也会一路传播到 0**，不会基于假反馈闭环。
这就是当初"云台满输出顶限位"那类问题的通用兜底。

### 4. 板间通信（多 C 板）

**RMCS 的做法**：每块板一个 board 对象，靠 USB 序列号区分。

```cpp
gimbal_board_  = std::make_unique<GimbalBoard>(..., get_parameter("board_serial_gimbal_board"));
chassis_board_ = std::make_unique<ChassisBoard>(..., get_parameter("board_serial_bottom_board"));
```

**我们的改造**：补上 C 板 USART3（丝印 UART2，4pin 口）的透传。

```cpp
} else if (uart == Spec::kUarts.kUart2) {
    node_.handle_uart2_rx(data.uart_data);
}
```

新增话题 `/sentry/uart2/rx` / `/sentry/uart2/tx`，原始字节进出，协议解析交给上层。
这样工程（3 板）、平衡（2 板）的板间通信有了通道。

> ⚠️ **还差一步**：RMCS 有 `BoardClockLifter` 做**板间时间戳对齐**（每块板时钟独立）。
> 多板之后自瞄的弹道预测需要统一时基，这块我们还没做。

---

## 三、PID 增益换算表

单位从"原始电流"换成"转矩 N·m"后，增益必须换算。
公式（`ratio` = 减速比，只对底盘轮 ≠ 1）：

```
Kp_torque = Kp_raw * ratio * torque_per_raw
Ki_torque = Ki_raw * ratio * torque_per_raw
Kd_torque = Kd_raw * ratio * torque_per_raw
max_out   = max_out_raw * torque_per_raw
```

各电机的 `torque_per_raw`（输出端）：

| 电机 | `torque_per_raw` | τ_const | 电流量程 |
|---|---|---|---|
| M3508 @14:1 | **2.6699e-4** N·m/raw | 0.0156228 | 16384 ↔ 20 A |
| M3508 @1:1 | 1.9070e-5 | 0.0156228 | 16384 ↔ 20 A |
| M2006 @1:1 | 5.0000e-6 | 0.005 | 10000 ↔ 10 A |
| GM6020 @1:1 | **7.4100e-5** | 0.741 | 30000 ↔ 3 A（电压帧 `0x1FF`；30000 = `DJI_GM6020_MAX_VOLTAGE`，属等效量纲） |

输出端最大转矩：

| 电机 | max_torque |
|---|---|
| M3508 @14:1 | **4.374 N·m** |
| M3508 @1:1 | 0.3125 |
| M2006 @1:1 | 0.05 |
| GM6020 | 2.223 |

### 已换算的增益

| 参数 | 原（raw） | 现（N·m） |
|---|---|---|
| `wheel_vel_kp` | 200 | **0.74756** |
| `wheel_vel_ki` | 0.01 | 3.7378e-5 |
| `wheel_vel_kd` | 0.1 | 3.7378e-4 |
| `wheel_vel_max_out` | 16000 | 4.2718 |
| `wheel_vel_max_iout` | 1000 | 0.26699 |
| `yaw_velocity_kp` | 20000 | **1.48200** |
| `yaw_velocity_ki` | 2.0 | 1.4820e-4 |
| `yaw_velocity_kd` | 1.0 | 7.4100e-5 |
| `yaw_velocity_max_out` | 30000 | 2.2230（= 满量程；**yaml 里刻意压到 0.05**） |
| `pitch_velocity_kp` | 3200 | **0.237120** |
| `pitch_velocity_ki` | 20.0 | 1.48200e-3 |
| `pitch_velocity_kd` | 37.0 | 2.74170e-3 |
| `pitch_velocity_max_out` | 30000 | 2.2230（同上，yaml 压到 0.05） |
| `friction_kp` | 630 | **0.012014** |
| `friction_max_out` | 16000 | 0.305126 |
| `trigger_kp` | 320 | **1.6e-3** |
| `trigger_max_out` | 10000 | 0.05 |

> 云台速度环这几个系数是按 GM6020 `kRawCurrentMax = 30000` 算的（早期版本用过
> 25000，那张表已经作废）。"现（N·m）"列是**换算值**；yaml 里 `max_out` 用的是
> 更保守的首轮值 `0.05`，别把这一列当成实际生效值。

**角度环不需要换算**（输入 rad、输出 rad/s，与电流无关）：
`yaw_angle_*` / `pitch_angle_*` 保持原值。

> YAML 里每个参数后面都标了原宏数值，方便对照。

---

## 四、验证

### 单元测试（25 个）

```text
sentry_bridge  test_dji_motor     14 tests  PASSED
sentry_control test_unit_chain    11 tests  PASSED
                                 -----------
                                 25 tests  PASSED  （0 failures）
```

其中 4 个是本轮"转矩口径"新增的用例：
- `MaxTorqueMatchesMotorSpec` —— 四种电机的输出端最大转矩
  （M3508@14 = 4.374、M3508@1 = 0.31245、M2006 = 0.05、GM6020 = 2.223）
- `FullTorqueMapsToFullRawCurrent` —— 满转矩 → 满 raw，超量程限幅
- `HalfTorqueIsAboutHalfCurrent` —— 线性度
- `ReversedFlipsBothFeedbackAndCommand` —— 反向电机的符号一致性

> 测试数的权威口径见 `VERIFICATION.md` 第 7.7 节。

### 全栈

```
  sentry_bridge:       就绪：9 个电机，下行 500 Hz
  imu_ekf:             就绪
  chassis_controller:  就绪：500 Hz，功率限制 45.0 W
  gimbal_controller:   就绪：1000 Hz，pitch 限位 [-0.66, 0.24]
  shoot_controller:    就绪：摩擦轮 -655 / 655 rad/s
  referee:             就绪
  sentry_ui:           就绪

新增话题：
  /sentry/uart2/rx   /sentry/uart2/tx
```

---

## 五、还没对齐的

| RMCS 有 | 我们 | 影响 |
|---|---|---|
| `BoardClockLifter` 板间时钟对齐 | ❌ 没有 | 多板车型的时间戳不统一，自瞄弹道会算错 |
| 接口细粒度化（`/referee/shooter/heat_limit` 而非一个大结构体） | ⚠️ 仍是 `RefereeStatus` 聚合 | 单个字段错仍会影响整条消息（已用正确的偏移 + 测试缓解） |
| 每块板一个 board 对象 | ⚠️ 只补了 UART2，还没做多板实例 | 真正多板车型还需要 |
| 达妙 / CyberGear 支持 | ❌ 没有（**RMCS 自己也没有**） | 平衡/企鹅 mini 车型仍不可行 |

---

## 六、一句话总结

> RMCS 不是"把我们踩的坑填了"，而是**把"会产生那些坑"的抽象层次换掉了**。
> 这次的改造就是把这层抽象补上：
> 控制器只跟 `/<部位>/<物理量>` 打交道，CAN 帧、电机型号、原始电流、
> 减速比、方向符号全部封在 `DjiMotor` 里，**无效值统一用 NaN 表达**。