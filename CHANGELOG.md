# 修改日志 / Changelog

本仓库记录 Sentinel RMCS 上位机化迁移。每次有实际行为变化都单独提交，提交信息保持
`type(scope): summary` 格式，便于回滚和交叉审查。

## 2026-09-20

### 安全加固基线（进行中）
- 云台控制器加入 `enable_output=false` 默认硬门，节点启动不会自动给电机出力。
- 加入下档保持 + 离开下档的解锁边沿，禁止开机即自动 arming。
- `MODE_RC_ERR`、`MODE_ERROR`、遥控器解析异常统一零输出。
- 云台速度环默认改用 IMU 角速度，禁止 GM6020 粗量化 rpm 进入速度内环。
- 首次闭环输出限幅降到 10%（后续进一步验证前保持保守值）。
- Docker compose 默认 `restart: "no"`，默认节点集合为
  `bridge,imu,referee`，不自动启动云台/底盘/射击控制器。
- 新增 `sentry-safe-off.sh`，用于 NUC 上电后第一时间的物理安全落闸。
- `rebuild.sh` 默认只编译，不自动启动容器；只有显式 `--start` 才允许启动。
- `nuc.ps1 push` 同步源码和安全配置，默认不启动容器。

### 待完成
- BMI088 原始轴到车身轴的安装矩阵对齐（原 C `BMI088_BOARD_INSTALL_SPIN_MATRIX`）。
- 云台位置环与速度环统一到同一反馈坐标系。
- INIT 超时/堵转保护，PID 积分 anti-windup 和 NaN/Inf 输入防护。
- 开环小力矩方向验证后，才允许逐步打开 `enable_output`。