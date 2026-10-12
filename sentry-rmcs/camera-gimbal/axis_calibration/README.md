# 小云台手动轴标定

入口：<http://10.24.5.100:18080/autoaim/calibration>，主相机页面也有入口。
仅用于当前轻量小云台 C 板 `D4-B14D-9BA6-62BD-82C8-8C87-0F94`。
服务被动订阅编码器、IMU、板状态与控制状态，不创建电机命令发布器。

## 操作

1. 两轴供电、反馈在线且输出关闭时，把镜头大致放在机械中间，放稳后点“记录当前机械中位”。无需找绝对准确的零点。
2. 选择向左、向右、向上或向下，点“开始”，再用手转动对应轴。默认提示 10°，可改为 2–45°。
3. 页面以 10 Hz 刷新相对中位的角度和最近 5 秒曲线。到自己确认可用的位置，放稳约半秒，点“记录当前位置”。目标角度只是提示；不要强推止挡。
4. 每次记录后回到中位附近（±2°），再做下一方向。四个方向记录完后点“保存机械标定”。

按镜头的实际左、右、上、下选择方向，程序记录编码器符号，即使板倒置也不预设方向。
单侧可记录 2–45°，每轴两侧合计不超过 90°；这些校验不会物理阻止手动转动。
跨轴移动超过 2°、反馈过期、板序列号不符、输出开启或非零命令都会拒绝记录。
断电会取消当前动作，已记录的中位和端点仍保留。

## 保存与加载

NUC 目录：`/home/spark/sentry-rmcs-deploy/camera-gimbal/data/current_board/axis_calibration/`。

- `draft.json`：每次操作保存的中位与端点；服务重启可恢复，进行中的动作不恢复。
- `axis_calibration.json`：完整记录、未验证项目与配置 SHA-256，可从网页导出。
- `current_board.calibrated.yaml`：独立小云台配置，每个端点向内留 1° 余量。
- `manual_trace_*.csv`：记录中位之后的 10 Hz 编码器、时间、在线状态与当前方向。

`deployment_20261012/start.sh` 校验保存文件的板序列号、哈希、角度范围和关闭输出状态，
然后在下次启动使用 `mechanical.override.yaml` 加载配置。保存本身不重启控制器。
配置仍为 `enable_output: false`、两轴 `output_sign: 0`，不改变哨兵配置。

本页面完成的是机械中位、可用范围和手动转动方向记录。
电机主动出力方向、倒置 IMU/相机外参、PID 和端到端跟随仍需另行验证；原始 IMU 积分只作为诊断记录。

## 验证

在 NUC 的标定容器运行：

```bash
docker exec camera-gimbal-axis-calibration bash -lc \
  'source /opt/ros/jazzy/setup.bash && source /opt/sentry_ws/install/setup.bash && python3 -m unittest discover -s /axis -p "test_*.py" -v'
```

13 项测试覆盖编码器回绕、倒置方向、过期数据、跨轴移动、输出状态、重复操作、
完整/不完整保存、板序列号与配置哈希。API 测试使用模拟数据和临时文件，不修改实机标定。
