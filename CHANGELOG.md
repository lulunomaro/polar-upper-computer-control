# 修改日志 / Changelog

本仓库记录 Sentinel RMCS 上位机化迁移。每次有实际行为变化都单独提交，提交信息保持
`type(scope): summary` 格式，便于回滚和交叉审查。

## 2026-09-23

### 记录器时间诊断
- 修复滚动 CSV 同步写盘阻塞 ROS 记录回调；后台有界快照写入后，NUC 验证采样最大间隔从周期性 160–190ms 降至 11.40ms（仅记录器，不是完整控制延迟）。
- 增加原始 IMU 和桥实际处理分支的只读诊断，区分视觉有效输出、丢失保持与重捕等待；桥回归扩充至 44 项。
- 保留接收年龄字段，追加 ROS 消息头年龄、ROS 纳秒时间和实际采样间隔，避免把收到消息当作源数据新鲜。
- 支持独立记录路径；在 NUC 输出关闭时完成短时验证，未修改控制行为。
- 消息头时间不是相机曝光时间；完整链路延迟和脱锁问题仍未解决。

### NUC 近距离横移排查（仍在实机复测）
- 跟踪器使用真实图像尺寸，按原始索引同步筛选二维检测和三维位姿，拒绝非有限角点/位姿。
- 单板滤波在帧间隔异常或类别/颜色变化时重置；横向时间常数改为 20ms，竖直保留 50ms。
- 自瞄俯仰目标严格钳在配置软限位内，避免实际角度超调后把目标限位逐次向外抬高。
- 视野附近的稳定重捕使用 80ms 确认，远处可疑方向保留 250ms；较快开始跟随不提前放行开火。
- 桥回归扩充到 41 项；新增 C++ 观测筛选/滤波回归及镜像补丁。
- 100Hz 记录增加目标指令和接收年龄，区分目标丢失、重捕等待、参考角限速和俯仰限位。
- 已在 NUC 编译、部署并进行闭环测试；用户仍反馈大幅横移脱锁，不能视为已完全修复。
- 单板运动预测只完成编译与离线检查，尚未部署或验证，本次主分支提交不包含该实验改动。
  现场证据和参数试验见 `analysis/NEAR_FAST_20260923.md`。

### 本地审计：传统自瞄桥
- 拒绝非有限 IMU/云台反馈，防止 Inf 导致回调异常、NaN 被 min/max 钳成合法极限角。
- 姿态/云台反馈超过 0.30 s 后不再重新签发新命令；前馈加入独立过期检查。
- `hold_loss` / `hold_glitch` / `hold_reacq` 和脏帧清零前馈，拒绝的角度不进入速度回归。
- 新增不依赖 ROS 的回调回归入口，连同原有数学用例共 34 项通过；不代表 DDS/硬件验证。
- 同一组桥修复已应用到 `rl-autoaim` 工作目录，同时保留该分支原有的 7 项 IMU 格式。
- RL 分支的部署链修复与未完成集成见该工作目录 `autoaim_rl/docs/AUDIT_20260923.md`。

## 2026-09-22

### 自瞄追丢修复
- `polarbear/rmcs-autaim:1.5`：修复 TrackerV2 单装甲板状态误判发散。
  `update()` 已把 `vx/vy` 限到 ±10，但 `diverged()` 仍用 >5 删除模型，导致快速横移时
  “框还在、tracking 掉、云台转走”。现在阈值统一，并补齐 z/vz/rotation_speed 限幅；
  第一轮实测又抓到 `predict()` 后 z 漂到 -2.050 的一次残留发散，已在预测步后再次限幅。
- 第二轮又抓到单板 anchor 错关联把 EKF x/y 推到公里级，加入 300px 角点残差门控；
  所有候选都不可信时用当前检测重开航迹。输出关闭的快速横移验证中，新容器 diverged=0，
  桥侧连续 accept 约 10 秒。
- 单板场景新增 `DirectArmorState` 降级：只看到一块 3D 装甲板时直接跟踪 PnP 板中心，
  绕过 11 状态整车 EKF。0.5 N·m 台架闭环实测 yaw 误差中位 0.37°、p95 3.28°、
  实测 yaw 速度 max 0.83 rad/s，连续 accept 19s/11s/35s。
- 单板目标加入 50 ms PnP 低通；大幅横移/快速换向复测 yaw p95 10.84°→6.47°，
  pitch p95 10.58°→5.43°。
- 发散日志改为打印完整状态，便于现场一次定位。
- `docker/Dockerfile.autaim` 固化 `tracker_velocity_divergence_fix.patch`，后续重建镜像不会丢修复。
- NUC 侧 `ws_install` 重新编译落地，容器实际参数已与仓库 `sentry.yaml` 一致：
  `aim_max_slew_rad_s=2.0`、`yaw_angle_max_out=1.5`、`pitch_angle_kp=20.0`、
  `pitch_velocity_max_out=0.9`、`max_gimbal_torque=1.2`。


## 2026-09-20

### 安全加固
- 新增 `.
uc.ps1 yaw-test` 一键 yaw-only 0.25 N·m 回中测试：自动编译、启动、采集、判定并安全落闸。
- 修复 DJI 电机 CAN 大小端：原车是大端，移植版误用小端，导致反馈角/rpm/电流乱码、0.02 指令被放大到约 0.24。
- `2f49068` 明确 ET08A 的 `s[0]=SC` 是云台模式开关，`s[1]=SB` 不是云台安全开关。
- `1b006b0` 加入受控开环小力矩极性测试工具和 100 Hz 零输出符号记录工具。
- INIT/IMU 顺序修正：先用电编码器回机械中值，成功后才锁存 IMU 零位。
- `32deac4` 初始化仓库；云台默认禁止输出、下档保持后离开才解锁、RC_ERR/ERROR 零输出。
- `f99691a` BMI088 按原车 `BMI088_BOARD_INSTALL_SPIN_MATRIX` 映射到车身轴，修复 pitch/roll 串轴。
- `6121847` PID 对 NaN/Inf 零输出，`max_iout=0` 改为禁用积分，加入条件积分 anti-windup。
- `9b22dba` 首轮输出限幅 0.05，积分上限压到 0.02/0.03；丢目标先保持 1 秒再扫掠。
- `14527ad` `nuc.ps1 push` 先执行安全落闸，再同步和编译。
- `e5cd0f7` 补齐 sentry_tuner 导入测试。

### 当前状态
- 默认节点：`bridge,imu,referee`。
- 云台 `enable_output=false`，不会自动出力。
- 已记录安全上电和方向验证流程：`sentry-rmcs/docs/SAFETY_BRINGUP.md`。
- 测试：C++ 24 项、Python 1 项，全部通过。
- 待办：实车手转云台确认 motor/imu 方向和量级后，才允许开环输出。
### 相机 / 推理吞吐
- 相机试到 80 fps：采集 80.0 FPS，CPU 推理仅 32~36 FPS，确认瓶颈在推理。
- 容器内补 `intel-opencl-icd`，OpenVINO 可用设备变为 `['CPU','GPU']`；
  `infer_device` 切到 GPU 后检测器实测 60 FPS。
- 镜像升级 `polarbear/rmcs-autaim:1.6`，相机配置保持 80 fps。

### 80fps/GPU 闭环复测
- 30 秒大幅横移：检测器 60 fps；Yaw 中位/p95 2.30°/7.64°，Pitch 中位/p95 1.38°/5.53°，
  最长连续跟踪 16.34 s。
- 结论：吞吐提升明显，但“中心感”剩余误差主要来自云台参考/控制延迟，不是相机采集瓶颈。

### 云台参考/控制延迟实验
- 80fps/GPU 下对比低通、alpha-beta、分轴前导、Yaw 前馈+1.8 速度刀；
  前馈/预测版本均使 Yaw p95 变差，最终回退到 50ms 低通 + 1.5 rad/s cap + 前馈关闭。
- 剩余约 80ms 延迟若要继续压低，需要帧-IMU 硬件时间戳同步。

### 帧-IMU 硬件同步代码路径
- sentry_bridge 新增 PWM7 下降沿捕获 + `/sentry/camera_exposure_quarter_us`；
- imu_ekf 使用 C 板 gyro timestamp 做 dt，并在 Attitude 中透传；
- sentry_adapter 新增曝光事件输出和板端 IMU timestamp；
- 现场无法接相机 Line2，配置保持 `use_hardware_sync:false`，镜像冻结为
  `polarbear/rmcs-autaim:1.7`。

### 底盘台架联调
- `chassis_controller` 新增默认关闭的 `bench_no_rc` 台架旁路；只影响底盘，不启动 shoot。
- 低速前进脉冲 `vx=0.10 m/s`：实测底盘 `vx` 中位 0.086 m/s，四轮均转动，功率约 13 W；
  `/sentry/shoot/motor_commands` 发布者为 0，拨弹盘未被下发。
- 新增 `tools/chassis_pulse_test.py` 作为只发底盘命令的可重复测试脚本。

### 底盘三轴运动学
- 低速验证前进/横移/原地转：指令 `vx=0.10`、`vy=0.10`、`wz=0.35` 对应实测均值
  `0.086 m/s`、`0.082 m/s`、`0.328 rad/s`，四轮反馈全部有效。
- 新增 `tools/chassis_kinematics_test.py`；测试环境只启用 `bridge,imu,chassis`，
  未启动 shoot，拨弹盘无命令发布者。

### 底盘静止抖动修复
- 2 号轮编码器零速噪声触发速度环积分，静止时持续输出 +0.5 N·m。
- 新增 `wheel_standstill_deadband: 0.20 rad/s`；目标≈0 且反馈在死区内时清零 PID、输出 0。
- 实测 6 秒 IDLE：四轮速度噪声 max 0.0018 rad/s，底盘电机命令全部为 0。

### 底盘突然加速防护
- 模式切换时清四轮 PID 积分和上一拍力矩，避免跨模式积分残留。
- 新增 `max_wheel_torque_slew_nm_s: 5.0`，力矩按斜率爬升，消除 0→限幅的突跳。
- 保留静止死区；改动不涉及 shoot/拨弹盘。

### 自瞄回归修复 / Yaw 堵转诊断
- 硬件同步未接线时，适配器误用了 C 板时间戳，破坏 fallback 的 host-clock IMU 快照匹配；
  已恢复 IMU EKF 和 sentry_adapter 的 host-clock 路径，硬件同步代码保留但禁用。
- 低力矩验证时 Yaw 电机命令有效（+0.5 N·m、原始电流 4816），但 velocity=0、角度几乎不变，
  判定为机械堵转/限位，不是自瞄控制算法。
