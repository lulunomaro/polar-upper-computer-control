# Pitch 方向标定记录（2026-09-21 台架实测）

> 目的：确定"上位机/自瞄给的 pitch 正数"在这套代码里到底是**抬头**还是**低头**。
> 方法是把云台推到两个机械止点，同时读 IMU 和电机编码器，用两点定符号。
> 触发原因：自瞄追踪时出现"越追越偏、丢目标后云台大幅转动"的现象，方向约定必须先钉死。

---

## 一、结论（一句话）

在这套流水线（**与原车固件同一个坐标系**）里：

| 量 | 正方向 = | 负方向 = |
|---|---|---|
| `imu.pitch` | **炮口向下（低头）** | 炮口向上（抬头） |
| 电机编码器角 `motor.angle` | **炮口向下（低头）** | 炮口向上（抬头） |
| 自瞄 `command.gimbal_pitch` | **炮口向下（低头）** | 炮口向上（抬头） |

**行程内"增大 = 向下"，IMU 与电机同号，控制器不需要任何反转。**

---

## 二、实测两点

零输出观察模式（容器只跑 `bridge + imu`，无云台控制节点），
手推到止点后读 `/sentry/attitude` 与 `/sentry/motors`：

| 物理位置 | imu.pitch [rad] | motor.angle [rad] | raw_ecd | raw_rpm | raw_current |
|---|---|---|---|---|---|
| 最高点（炮口朝天、最大仰角） | **-0.6373** | **+1.9942** | 6696 | 0 | -107 |
| 最低点（炮口朝下、最大俯角） | **+0.6461** | **-3.0112** | 170 | 0 | -128 |

推导：

- IMU 增量 = `0.6461 - (-0.6373)` = **+1.2834 rad ≈ 73.5°**
- 电机增量 = 跨 ±π 取最短弧，`6696 -> 8192/0 -> 170` = +1666 counts = **+1.2778 rad ≈ 73.2°**
- 两者 **同号、幅值差 0.4%** ⇒ 单圈编码器未跳圈、1:1 直驱、IMU 的 pitch 轴就是云台 pitch 轴（不是 roll 轴）
- `motor.angle = raw_ecd * 2π/8192 - π`，无零点偏移、无反向

物理上是从"最高"走到"最低"，而两个读数都**增大** ⇒ **增大 = 向下**。

---

## 三、这套符号与原车固件完全一致（不是移植引入的）

| 检查项 | 原车 `StandardRobotpp-sentry` | 本仓库 RMCS 移植版 | 一致？ |
|---|---|---|---|
| IMU 轴映射 | `BMI088_BOARD_INSTALL_SPIN_MATRIX = [0 1 0; -1 0 0; 0 0 1]`（`IMU_task.c:47`） | `body_x=raw_y, body_y=-raw_x, body_z=raw_z`（`imu_ekf_node.cpp:405`） | ✅ 逐项相同 |
| 俯仰角公式 | `INS.angle[1] = asinf(-2*(q1q3 - q0q2))`（`IMU_solve.c:456`） | `pitch = asin(2*(q0q2 - q3q1))`（`imu_ekf_node.cpp:119`） | ✅ 同一式子 |
| 云台 pitch 电机方向 | `GIMBAL_DIRECT_PITCH_DIRECTION = 1`，`ecd*2π/8192 - π` | bridge `cfg(kM6020, 2, ratio 1.0, reversed=false)` | ✅ 同向 |
| 机械中值 | `GIMBAL_DIRECT_PITCH_MID = 2.732` | `pitch_mid: 2.732`（沿用原车值） | ✅ 同一个数 |
| 俯仰限位 | `GIMBAL_UPPER_LIMIT_PITCH = 0.24` / `LOWER = -0.66` | `pitch_upper_limit: 0.24` / `pitch_lower_limit: -0.66` | ✅ 同一组 |

**旁证（现象级）**：原车 `gimbal_yaw_pitch_direct.c` 里 `SEARCHING`（丢目标搜索）会把
`reference.pitch` 设成 `GenerateSinWave(0.05, 0, 5) + 0.15`。
实车把 SC 拨到上档（进入 `AUTO_AIM`）时观察到"**云台直接往下转**"，
而命令值是 **+0.15** ⇒ 与"正数 = 向下"完全吻合。

---

## 四、机械行程、零位、限位复核

以"启动时 `INIT` 把云台开到 `pitch_mid` 并在该处锁 IMU 零位"为前提：

| 项 | 值 | 说明 |
|---|---|---|
| 水平位（`imu.pitch == 0`）对应的电机角 | **≈ 2.633 rad** | 实测该处 `imu.pitch = +0.004`，可视为水平 |
| 配置的 `pitch_mid` | 2.732 rad | 比水平位低 0.099 rad（5.7°），原车值，`INIT` 会开到这儿 |
| 相对该零位的物理可动范围 | 上 **-0.736** / 下 **+0.547** | 由两个止点换算 |
| 配置限位 | `pitch_lower = -0.66`（抬头）/ `pitch_upper = +0.24`（低头） | 均在机械行程内：抬头距止点余量 0.076 rad（4.4°），低头余量 0.307 rad（17.6°） |

结论：**现有 `pitch_mid` 与限位在物理行程内、可安全使用，不改成"看起来对称"的值。**

> 提醒：限位是相对"启动时锁定的零位"的。若在炮口贴住最大俯角时上电，
> `INIT` 仍会先开到 `pitch_mid`（此时用编码器角做反馈），到位后才锁 IMU 零位——
> 所以上电前必须保证俯仰轴**能自由转**，不要顶在止点上电。

---

## 五、给自瞄 / 上位机的约定（重要）

1. **固件侧不翻符号**。原车就是这个约定，我们逐项对齐了。
2. 自瞄算出来的 pitch 必须是**同一个量**，即
   `当前俯仰角 = asin(2*(q0q2 - q1q3))`（或等价地 `attitude.pitch - 启动零位`）；
   线上 `/sentry/command` 的 `gimbal_pitch` 就是直接进角度环的参考角（限幅 `[-0.66, +0.24]`）。
3. **如果自瞄内部写的是"正 = 抬头"**（新手常见的写法，比如
   `pitch = atan2(dz, dist)` 取正表示目标在上方），那它发出来的目标角就是**反的**：
   云台会朝目标的反方向走，表现为"越追越偏 → 目标甩出视野 → 丢目标后还在朝错误方向顶"。
   **这种情况要在自瞄侧翻，不要在云台侧翻**（云台侧翻会把速度环变成正反馈）。
4. 30 秒验证法：SC 拨到上档（自瞄模式），让自瞄固定输出 `target_pitch = +0.2`：
   - 炮口**向下**走 ⇒ 约定一致，正常；
   - 炮口**向上**走 ⇒ 自瞄需要在该通道乘 `-1`。

---

## 六、复现命令

```powershell
# 容器只跑 bridge + imu（零输出）
ssh nuc "docker exec sentry-rmcs bash -lc 'source /opt/sentry_ws/install/setup.bash && timeout 5 ros2 topic echo /sentry/attitude --once'"
ssh nuc "docker exec sentry-rmcs bash -lc 'source /opt/sentry_ws/install/setup.bash && timeout 5 ros2 topic echo /sentry/motors --once' | tail -20"
```

先手推到最高点读一次，再手推到最低点读一次，比较 `pitch` 与 `motor.angle` 的符号即可。

> 复现前提：容器**只跑 `bridge + imu`**（没有 gimbal 控制节点），
> 即 `SENTRY_ENABLED=bridge,imu`。这样电机不可能出力，可以放心手推。
> 也可直接用 `.\nuc.ps1 imu`（看 `/sentry/attitude`）和 `.\nuc.ps1 state /sentry/motors` 读两组数。

---

## 七、相关文件

```
StandardRobotpp-sentry/application/IMU/IMU_task.c:47     BMI088_BOARD_INSTALL_SPIN_MATRIX
StandardRobotpp-sentry/application/IMU/IMU_solve.c:456   pitch = asin(-2*(q1q3 - q0q2))
StandardRobotpp-sentry/application/gimbal/gimbal_yaw_pitch_direct.c:370/396/426/433
StandardRobotpp-sentry/application/robot_param_sentineil.h:114/125/126/130/133
sentry-rmcs/ros2_ws/src/sentry_bridge/src/board_bridge_node.cpp:98
sentry-rmcs/ros2_ws/src/sentry_bridge/include/sentry_bridge/dji_motor.hpp:133
sentry-rmcs/ros2_ws/src/sentry_control/src/imu_ekf_node.cpp:119/139/405
sentry-rmcs/ros2_ws/src/sentry_control/src/gimbal_controller_node.cpp:732-733   pitch_output_sign_ 施加处
sentry-rmcs/ros2_ws/src/sentry_control/src/gimbal_controller_node.cpp:807-812   current_pitch()（IMU 零位 / 单圈角 ±π wrap）
sentry-rmcs/ros2_ws/src/sentry_control/src/gimbal_controller_node.cpp:422-438   latch_imu_zero()（INIT 后锁 IMU 零位）
sentry-rmcs/ros2_ws/src/sentry_bringup/config/sentry.yaml   gimbal_controller 段的 pitch 注释（不写行号，避免漂移）
```

---

## 八、相关文档

| 文档 | 这里要看什么 |
|---|---|
| `SAFETY_BRINGUP.md` 第 8 节 | 术语与坐标系速查（SC / SB、`pitch > 0` 的含义） |
| `AIM_SAFETY.md` 第 8 节 | `aim_max_slew_pitch_rad_s` 的取值，以及"两个行程"的区别 |
| `VERIFICATION.md` 第五节第 2 条 | "坐标系变了必须重标"这条旧结论已被本文实测推翻 |
| `MIGRATION.md` 第 2 节 | 原宏 → yaml 参数对照（含 `pitch_mid` / 限位） |
| `TUNING.md` 第 8 节 | `pitch-id` 慢斜坡辨识重力前馈（**不是阶跃**） |

> 结论一句话：**pitch 正 = 低头（向下）**；IMU 与电机同号；
> `pitch_mid = 2.732`、限位 `[-0.66, +0.24]` 都在机械行程内，
> 控制器与桥都不需要翻转。自瞄若用"正 = 抬头"的约定，只能在自瞄侧乘 −1。
