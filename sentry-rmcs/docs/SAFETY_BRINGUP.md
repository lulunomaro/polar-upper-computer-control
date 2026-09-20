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
- NUC 闭环位置环/速度环都使用 IMU
- BMI088 原始轴已按原车 `BMI088_BOARD_INSTALL_SPIN_MATRIX` 映射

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

只有在上面稳定后再逐级放大：

```text
0.05 -> 0.1 -> 0.2 -> 0.5 -> 1.0 -> 2.223
```

每次只改一个量，改完重新从下档保持 → 中档流程开始。

## 6. 紧急停止

优先级从高到低：

1. 整车电池断电；
2. 拔 GM6020 动力线 / CAN 线；
3. SC 拨回下档；
4. `docker compose down`；
5. 在 NUC 运行 `./sentry-safe-off.sh`。