# 修改日志 / Changelog

本仓库记录 Sentinel RMCS 上位机化迁移。每次有实际行为变化都单独提交，提交信息保持
`type(scope): summary` 格式，便于回滚和交叉审查。

## 2026-09-20

### 安全加固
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