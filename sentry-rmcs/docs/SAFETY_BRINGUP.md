# 哨兵云台上电与方向验证

> 先记住结论：**只要 `enable_output=false`，即使 gimbal 节点在跑，也不会给 GM6020 输出。**
> 只要 C 板没有收到非零 CAN 指令，NUC 侧闭环就不可能让云台持续抽搐。

## 0. 出厂安全默认

> ET08A 的云台模式开关是 **SC**：下=安全，中=IMU，上=自瞄。
> **SB 不是云台安全开关**，不要拿它做云台安全判断。

当前安全配置：

- `enable_output: false`
- `require_arm_cycle: true`
- 启动节点集合默认 `bridge,imu,referee`
- Docker `restart: "no"`
- 首轮 `max_gimbal_torque: 0.05`
- NUC 闭环位置环/速度环都使用 IMU（`angle_feedback_source` 必须**等于**
  `velocity_feedback_source`，不等时节点直接抛异常拒绝启动）
- BMI088 原始轴已按原车 `BMI088_BOARD_INSTALL_SPIN_MATRIX` 映射

逐项对照表（值都取自 `ros2_ws/src/sentry_bringup/config/sentry.yaml`）：

| 参数 | 值 | 谁在兜底 |
|---|---|---|
| `enable_output` | `false` | **代码默认也是 false**，yaml 丢了也不会出力 |
| `require_arm_cycle` | `true` | 代码默认也是 true。必须先 SC 下档保持 0.25 s 再离开才解锁 |
| `bench_no_rc` | `false` | 仅台架脚本用 `--no-rc` 临时打开，脚本 finally 会关回去 |
| `max_gimbal_torque` | `0.05` | ⚠️ **代码默认是 0.2223**，0.05 只写在 yaml 里 |
| 两个速度环 `max_out` | `0.05` | ⚠️ **代码默认是满量程 2.2230**，限幅只写在 yaml 里 |
| `init_timeout_sec` | `1.5` | 代码默认相同。INIT 超时直接锁死，不持续顶机械限位 |
| `command_timeout_sec` | `0.3` | 代码默认相同。上游 `/sentry/command` 超龄就不再跟旧目标 |
| 启动节点集合 | `bridge,imu,referee` | `docker/.env` 的 `SENTRY_ENABLED` |
| Docker restart | `no` | `docker/.env` 的 `SENTRY_RESTART_POLICY`（compose 里是 `restart: ${SENTRY_RESTART_POLICY:-no}`） |

> ⚠️「yaml 丢了也不会出力」这句**只对 `enable_output` / `require_arm_cycle` 成立**。
> 力矩上限（`max_gimbal_torque` 与两路速度环 `max_out`）**只在 yaml 里压小**，
> 代码默认值比它大 **4 ~ 44 倍**。所以「参数名写错 / 参数文件没加载 / 用 `ros2 run`
> 单跑节点」的后果不是"没效果"，而是**安全余量直接消失**。改完 yaml 请务必复核：
>
> ```bash
> ros2 param get /gimbal_controller max_gimbal_torque
> ros2 param get /gimbal_controller yaw_velocity_max_out
> ```

> 遥控器去抖：控制器只在**连续 0.3 s 收不到有效帧**时才判定掉线
> （`rc_online()` 里的固定 0.3 s，不是参数）。单帧 `online=false` 不会清 arm，
> 避免遥控器偶发丢包直接把云台打进安全态。

## 1. 第一次上电，必须物理隔离云台

1. 整车电池断电。
2. 拔掉 GM6020 的 CAN 线或云台电机动力线。
3. 只给 NUC 单独供电。
4. NUC 起来后先执行：
   ```powershell
   C:\Program Files\PowerShell\7\pwsh.exe -NoProfile -File .\nuc.ps1 safe
   ```
5. 确认没有任何 sentry 容器：
   ```powershell
   ssh nuc "docker ps -a --filter name=sentry-rmcs"
   ```
   输出应只有表头。

## 2. 只跑数据，不跑控制器

先只启动 bridge + IMU + referee：

```bash
ssh nuc
cd ~/sentry-rmcs-deploy/docker
grep '^SENTRY_ENABLED=' .env      # 必须含 bridge,imu,referee
docker compose up -d
```

此时不应该有 `gimbal_controller`、`chassis_controller`、`shoot_controller`。

## 3. 手转云台，验证方向和量级（仍然零输出）

保持 `enable_output=false`，只把 gimbal 节点加进启动集合：

```bash
ssh nuc
sed -i 's/^SENTRY_ENABLED=.*/SENTRY_ENABLED=bridge,imu,gimbal/' ~/sentry-rmcs-deploy/docker/.env
cd ~/sentry-rmcs-deploy/docker
docker compose up -d --force-recreate
docker logs -f sentry-rmcs
```

用手慢慢转 yaw/pitch，观察日志里的：

```text
[fb] motor yaw=... pitch=... | motor w=... | imu yaw=... pitch=... | imu w=...
```

必须确认：

- yaw 正方向转动时，`motor w` 和 `imu w` 同号；
- pitch 正方向转动时，`motor w` 和 `imu w` 同号；
- 量级接近，不是 IMU yaw 变化而 motor pitch 跟着动。

**只要有一个方向不一致，禁止打开 `enable_output`。**

## 4. 首次闭环

只有第 3 步通过后才能：

1. 确认 `angle_feedback_source=imu`、`velocity_feedback_source=imu`。
2. 确认 `max_gimbal_torque=0.05`、两个速度环 `max_out=0.05`。
3. 在容器里执行：
   ```bash
   ros2 param set /gimbal_controller enable_output true
   ```
4. SC 先在下档保持 0.25 秒，再切到中档。
5. gimbal 应进入 `MODE_INIT`，1.5 秒内到达中值；如果超时，会进入 `MODE_ERROR` 并且输出归零。
6. 出现异常就拨回下档，或直接断电。

## 5. 放大扭矩

### 5.1 先明白 `0.05` 是"故意的安全默认值"，不是 bug

`max_gimbal_torque: 0.05` 是**首轮上电的安全默认值**，不是配置错误，
也**不是"云台坏了"**。它来自原满量程 2.223 N·m 的约 2.2%，量纲是 N·m，
而且是**输出端的最后一道限幅**（代码里 `std::clamp(torque, ±max_gimbal_torque)`）。

> 现场最容易被误解的一点：**在最大俯角处 pitch 抬不起来，直接原因就是它。**
> 炮管在俯角止点上，重力矩 + 静摩擦需要更大的力矩才能脱开止点；
> 0.05 N·m 顶不动是**符合预期**的行为，不是失控、也不是接线问题。
> 另外两个速度环 `max_out` 也被压到 0.05（代码默认是满量程 2.2230），
> 所以"三轮限幅"同时生效，别只盯着其中一个。

### 5.2 放大的正确顺序：先辨识重力前馈，再逐步放大力矩

不要一上来就把 `max_gimbal_torque` 加到大数值 —— 那样炮管在止点附近会变成
「攒力 → 挣脱 → 砸回」的连续卡顿（2026-09-21 台架实测）。正确顺序：

1. 先用 `.\nuc.ps1 pitch-id` 的**慢斜坡**辨识重力前馈
   （默认 1.0 N·m 上限 / 0.02 rad/s，见第 7.2 节），把 `pitch_gravity_ff_cos` /
   `pitch_gravity_ff_sin` 填进 `sentry.yaml`。
2. 用 `.\nuc.ps1 pitch-test` 复测：`max_current` 应明显下降、`drift` 仍小。
3. **然后**再逐级放大 `max_gimbal_torque`（两路速度环 `max_out` 同步）:

   ```text
   0.05 -> 0.1 -> 0.2 -> 0.5 -> 1.0 -> 2.223
   ```

   每一级都要重新走"下档保持 0.25 s → 中档"流程，并确认：
   INIT 能到位、无卡顿、无自激、`[fb]` 日志里 motor/imu 同号。
4. 一旦出现卡顿/自激，**先把力矩降回上一级**，再拨 SC 下档落闸。

## 6. 紧急停止

优先级从高到低：

1. 整车电池断电；
2. 拔 GM6020 动力线 / CAN 线；
3. SC 拨回下档；
4. `docker compose down`；
5. 在 NUC 运行 `./sentry-safe-off.sh`。

---

## 7. 台架自动化脚本（`nuc.ps1`）

> **出问题就断电源**：下面是自动化流程，不是无人值守流程。
> 遥控器没电 / 不想插遥控器时加 `-NoRc`（透传成脚本的 `--no-rc`）：它会临时把
> `bench_no_rc=true` 并跳过 SC 档位检查。**脚本的 `finally` 一定会恢复**
> `bench_no_rc=false` / `require_arm_cycle=true` / `enable_output=false`，
> 然后跑 `sentry-safe-off.sh` 落闸；异常退出也一样。

| 命令 | 干什么 | 默认力矩 | 默认时长 |
|---|---|---|---|
| `.\nuc.ps1 yaw-test [target] [torque]` | yaw-only 回中。`target` 是**电机编码器目标角**（rad，不是 IMU yaw） | 0.25 N·m | 5 s |
| `.\nuc.ps1 pitch-test` | pitch-only 重力保持：只给 0.5 N·m 顶住炮管，看稳不稳（yaw 输出 0） | 0.5 N·m | 5 s |
| `.\nuc.ps1 pitch-step [step] [torque] [pitch_kp]` | pitch 小角度阶跃，验证闭环方向与到位 | 0.5 N·m | 脚本内定 |
| `.\nuc.ps1 pitch-id [torque] [rate] [span]` | pitch 重力前馈辨识（**慢斜坡**，见 7.2） | 1.0 N·m | 由 span/rate 决定 |

`pitch-step` 的位置参数顺序是 `step` → `torque` → `pitch_kp`，
第 3 个是**临时覆盖 pitch 角速度环 Kp**（默认 0.23712，原车标定值）：

```powershell
# step / torque / pitch_kp（-NoRc 是开关，位置随意）
.\nuc.ps1 pitch-step -0.05 1.0 -NoRc 0.5
```

`pitch-step` 注入的是**控制坐标**参考角（`LoopSignal.signal` 直接覆盖 `ref_pitch_`，
坐标 = `attitude.pitch - INIT 锁定的零位`），**不是**电机编码器角 ——
这一点和 `yaw-test --target-yaw-mid`（电机角）**不一样**，别混用。

### 7.1 为什么 pitch 不能用阶跃

pitch 被炮管重力压在最大俯角止点上。**力矩阶跃**会在止点/静摩擦处出现
「攒力 → 挣脱 → 砸回」的连续卡顿（2026-09-21 台架两次实测）。所以：

- 辨识重力前馈必须用 `pitch-id` 的**慢斜坡**（默认 0.02 rad/s ≈ 1.1 °/s），
  让每个角度点近似静态，稳态力矩才能当成重力矩。
- 即使做 `pitch-step`，节点侧 `max_torque_slew_nm_s`（默认 4.0 N·m/s）也会
  把阶跃变成斜坡；`pitch-id` 会再把它压到 1.0 N·m/s。
- 一句话：**别用"跳一下"去测被重力压住的轴**，测出来的是静摩擦不是控制特性。

### 7.2 `pitch-id` 要盯什么、保护阈值是多少

`pitch_gravity_id.py` 的保护（都在脚本里，不依赖人盯屏幕）：

| 阈值 | 默认 | 触发后 |
|---|---|---|
| `--abort-vel` | 0.30 rad/s | 实测角速度超限 → **立刻停输出**（说明不是在跟着参考角慢爬） |
| `--stall-sec` | 4.0 s | 力矩已贴上限（≥97%）且持续这么久 → 判定抬不起来，停输出 |
| `--max-tracking-error` | 0.30 rad | `abs(ref_pitch - ctrl_pitch)` 超限 → 停输出（卡住了） |
| `--max-current` | 28000 raw | 电流超限 → 停输出 |
| `--max-torque` | 1.0 N·m | 力矩上限（GM6020 额定 1.2 / 堵转 2.223） |
| `--torque-slew` | 1.0 N·m/s | 从 0 爬到 1.0 N·m 要 1 秒 |
| `--ramp-rate` | 0.02 rad/s | 40 s 走完 −0.40 rad 的行程 |

> **一旦触发 abort，脚本会跳过回程** —— 这是故意的：刚判过"抬不起来"，
> 不能马上再给一次力矩去做 return。

要盯着看的输出：

```text
[result] ctrl_pitch -> quasi-static torque (negative = upward support)
    ctrl_pitch=+0.100 rad  tau=-0.0731 N*m  (n=42)
[result] fit tau_g(theta) = -0.0812*cos(theta) + +0.0130*sin(theta)
[result] set pitch_gravity_ff_cos=-0.0812 pitch_gravity_ff_sin=0.0130
[verdict] aborted=False
```

- 采样条件：只收 `abs(imu_pitch_vel_raw) <= 0.05 rad/s` 的准静态样本，
  按 0.05 rad 分箱，**每箱 ≥5 个样本**才参与拟合；拟合至少要 3 个箱。
  箱不够会打 `[result] not enough finite quasi-static bins for a fit`
  —— 把 `--ramp-rate` 调更小重跑。
- 拿到系数后填 `pitch_gravity_ff_cos` / `pitch_gravity_ff_sin`，再用
  `pitch-test` 复测：`max_current` 应明显下降，而 `drift` 仍然小。
- 物理含义：`cos` 项是力臂（炮管重心到轴的距离），`sin` 项修偏心。

### 7.3 做完就固化

脚本改的参数**只在内存里**（`ros2 param set` 重启节点就没了）。
辨识/标定得到的值要写回 `config/sentry.yaml`，见 `TUNING.md` 第 7 节。

---

## 8. 术语与坐标系（现在可以放心看）

| 术语 | 含义 |
|---|---|
| SC | ET08A 的云台模式开关：**下=安全（无力）/ 中=IMU 手动 / 上=自瞄** |
| SB | 底盘/射击相关开关。**不是云台安全开关**，不要拿它判断云台 |
| `pitch > 0` | **炮口向下（低头）**；负数 = 抬头 |
| `imu.pitch` | BMI088 解算出的俯仰角，与原车固件同坐标系、同符号 |
| `motor.angle` | GM6020 单圈机械角 `ecd*2π/8192 - π`，与原车 `GetDjiFdbData()` 同口径 |
| 控制坐标 pitch | `attitude.pitch - INIT 锁定的零位`，就是 `/sentry/gimbal/state.pitch` |

> **这里不是"移植后坐标系变了"**：2026-09-21 用两个机械止点实测，`imu.pitch` 与
> `motor.angle` 同号（最高点 −0.637 / +1.994，最低点 +0.646 / −3.011，行程 1.28 rad），
> 与原车 `BMI088_BOARD_INSTALL_SPIN_MATRIX` + `GIMBAL_DIRECT_PITCH_DIRECTION=1`
> 逐项一致。所以 **pitch 侧不需要任何翻转，`pitch_mid` 与限位也不需要改**
> （限位两端都还在机械行程内：抬头余量 4.4°，低头余量 17.6°）。
> 完整推导与复现命令见 `PITCH_SIGN_CALIBRATION.md`。

---

## 9. 只能改 yaml + 重启容器的参数（`param set` 会静默失效）

节点里的热更新靠 `sentry_control/include/sentry_control/tunable.hpp` 的
`ParamBridge`：**只有注册了 `params_.on("<名字>", ...)` 的参数**才会在
`ros2 param set` 后真正改变控制逻辑。

没注册的参数：`param set` 会**返回成功**、`param get` 也会显示新值，
但节点内部用的还是旧值 —— 也就是**静默失效**。这几个安全相关的就属于这一类：

| 节点 | 参数 | 影响（param set 无效 = 你以为改了其实没改） |
|---|---|---|
| `shoot_controller` | `allow_no_referee_fire` | 裁判掉线时能否开火。以为打开了/关掉了，实际没变 |
| `shoot_controller` | `command_timeout_sec` | 上游超时后停止开火的门限 |
| `shoot_controller` | `trigger_speed_reverse` | 防堵转反转速度 |
| `shoot_controller` | `block_speed_threshold` | 判定堵转的转速阈值 |
| `chassis_controller` | `power_enable` | 功率限制总开关 |
| `chassis_controller` | `max_wheel_torque` | 单轮输出端力矩上限 |
| `chassis_controller` | `command_timeout_sec` | 上游超时后交还遥控器的门限 |

> 这些参数**只能改 `ros2_ws/src/sentry_bringup/config/sentry.yaml` + 重启容器**：
>
> ```powershell
> .\nuc.ps1 push                 # 同步 + 在 NUC 上编译
> .\nuc.ps1 start                # 重启容器让参数生效
> .\nuc.ps1 params shoot_controller   # 复核生效值
> ```

**怎么自己确认一个参数能不能热更新**：在源码里 grep
`params_.on("<参数名>"`（PID 增益用的是 `bind_gain("<参数名>"`）。
搜不到就是"只能改 yaml"。

> ⚠️ 这份清单会随代码变化。**判据永远是源码里的 `params_.on` 注册**，
> 不是本文档 —— 上面的表是 2026-09-21 交叉验证时点的快照。
> 相关：`TUNING.md` 第 4 节的注意事项、第 9 节（`loop_response` 收不到时的排查）。
> `TUNING.md`（远程调参）、`MIGRATION.md`（C 板 → NUC 对照）。