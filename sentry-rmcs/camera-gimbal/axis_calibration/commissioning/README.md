# 当前轻量相机云台：调试与网页设置

仅用于 C 板 `D4-B14D-9BA6-62BD-82C8-8C87-0F94`、ROS domain 43、CAN1
GM6020 yaw ID1 / pitch ID2。这里的控制源码和记录独立于哨兵配置。

## 用户入口

<http://10.24.5.100:18080/autoaim/settings> 的“小云台 · 出力与转速”支持：

- 出力上限：当前桥支持 `0.02–2.223` 驱动等效值，默认 `0.10`。
- Yaw、Pitch 转速分别设置：`0.05–33.51 rad/s`，默认各 `0.8 rad/s`（45.8°/s）。
- “热更新并保存”同步控制器运行参数与持久配置；不改变当前输出开关。
- 重启时仍关闭输出、两轴符号归零。机械中位、范围和哨兵文件不被设置接口修改。

GM6020 当前使用电压控制，出力字段不是实测 N·m。
保存路径是 NUC `camera-gimbal/data/current_board/axis_calibration/` 下的
`current_board.calibrated.yaml` 与 `axis_calibration.json`，两者以 SHA256 校验关联。
写入失败恢复运行值与原文件；文件恢复失败则关闭输出并报告错误。

## 本轮控制修正和验证范围

`controller_source/sentry_control` 与 `controller_source/sentry_bridge` 是这套小云台实际编译的独立源码快照。
在已有的 NUC `camera-gimbal/commissioning-src` 中替换同名包后，使用
`polarbear/sentry-rmcs:3.3.0b1` 镜像和该目录的完整依赖，单独构建到
`camera-gimbal/ws_install`。不要替换哨兵的安装目录。

```bash
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
cd /ws
colcon build --merge-install --packages-select sentry_bridge sentry_control \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
colcon test --merge-install --packages-select sentry_bridge sentry_control --return-code-on-test-failure
colcon test-result --verbose
```

此快照包括小云台当前姿态初始化、限位前 10°减速、600 秒输出租约及反馈速度
保护参数可恢复到默认 0.5 的修正。控制器允许最高 2.223，网页同时读取桥的
实际权限，当前桥最高 2.223，因此网页不会请求超出实际权限的出力。

控制方向已用两轴正反 10°动作验证：四次终点在 8.88–9.23°，未达到完美
角度跟踪；完整相机外参未验证。倒置 C 板按 Rx(pi) 旋转姿态及体轴 gyro/accel。
用户已报告能跟随，但认为速度慢；0.8 rad/s 的主观复测尚未完成。

实测调参还修正了低电流变化率导致制动滞后，以及遥控参考超前限幅影响轴探测。
默认两轴角环 Kp=4、速度环 Kp=0.4、Ki=0.001、积分输出上限 0.01、
电流等效变化率 2.0。设置页面只修改出力与转速，不自动调 PID。

Python 设置/标定 22 项、动作停止/恢复 8 项检查通过；独立控制器 C++
43 项检查通过。实际 HTTP POST 验证了即时更新、保存哈希、机械参数保持、
越界拒绝和输出保持关闭。这些检查不是实车命中率或完整外参标定。

## 记录与复现

- `follow_ready.json`：两轴双向动作验证凭据，网页启动时检查当前板身份。
- `records/commission_*`：成功、失败及停止的完整 CSV 和结果，须查看
  `probe_result.json` 的 `complete` / `error`，不能将所有轮次视为成功。
- `records/follow_20261012T223517/feedback_100hz.csv`：首次用户实际跟随记录；
  名称表示记录目标频率，收包/落盘时间列是实际采样依据。
- `records/settings_20261012`：最终配置、标定元数据、测试结果与实际二进制哈希。
- `automatic_axes.py`：受限轴探测；每次最多 10°参考步进，2°偏差停止界限，
  同时检查当前机械余量、反馈和独立关闭看门狗。
- `follow_logger.py`：只订阅，不启用输出；等待首次启动后记录最多 610 秒。

网页设置后可以返回视频页启动，600 秒后控制器自行关闭，也可随时点停止。
启动仍检查当前板、两轴新鲜反馈和已测范围；电池休眠时不会伪造在线状态。

## 2026-10-13 上限、帧率和抑振候选

网页开放整个电压驱动范围：2.223 等效值对应 CAN 30000，不是实测 N·m。
两轴速度可调至 33.51 rad/s（官方 320 rpm 空载速度）。原哨兵范围保持原样。
升级时保留用户设置 1.0、两轴各 2.0，不自动启动输出。之后网页保存值变为
出力 2.0、yaw 4.77、pitch 2.0；最终快照单独归档，不覆盖升级基线证据。

相机请求 80 FPS；预览保留 30 FPS，因为全幅 80 FPS 编码会挤占处理资源。
实测及仿真参数见 [数据包](../../simulation_data/20261012_camera80/README.md)。

用户复现了约 3.82 Hz 的持续 yaw 抖动。根据日志先部署可回退的抑振候选：
Yaw 角环 Kp 4.0 -> 2.0，速度环 Kp 0.4 -> 0.16，Pitch 和力矩/转速设置保持。
命令本身也在振荡，不能把 PID 候选视为已证实的唯一根因。
用户已将电机断电，候选已保存但没有修改后的实机复测。
`apply_yaw_damping.py` 只在输出关闭、当前板身份和配置哈希匹配时写入候选。
