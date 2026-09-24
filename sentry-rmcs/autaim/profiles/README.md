# 自瞄配置快照与切换

2026-09-24 从 NUC 核对的配置：

| 层 | 仓库文件 | 当前值 |
| --- | --- | --- |
| 云台控制 | `../../ros2_ws/src/sentry_bringup/config/sentry.yaml` | yaw 手动/自瞄速度上限 2.2 rad/s、速度环力矩上限 1.2 N·m；pitch 外环上限 2.0 rad/s；默认 `enable_output=false` |
| 相机与 RMCS 执行器 | `../sentry_autoaim_cam.yaml` | `update_rate=100 Hz`；采集请求 `framerate=160 Hz`，与 NUC 当前 `/cfg.yaml` 一致 |
| 检测器 | `../autoaim_config.yaml` | 模型输入 416；边缘留白 10 px；可视化 30 fps |
| 弹道偏置与跟踪模式 | `ballistic_adjust.20260924.single.json` | yaw/pitch 偏置均为 0°；`single` 模式 |

`sentry_autoaim_cam.80fps.yaml` 是此前 Git 默认值（执行器 1000 Hz、采集请求 80 Hz）的完整快照，便于回退对比。当前 160 Hz 是设备上实际设置，尚不能仅凭请求帧率断言检测器处理帧率提高。网页和服务脚本在 `../streamer/`，补丁在 `../patches/`，均由 Git 管理。

切换相机配置时，从仓库根目录选定完整 YAML，复制到 `sentry-rmcs/autaim/sentry_autoaim_cam.yaml`，审阅 Git 差异后同步到 NUC 的 `~/sentry-rmcs-deploy/autaim/sentry_autoaim_cam.yaml`。`aa_cam` 将该文件只读挂载为 `/cfg.yaml`；重启 `aa_cam` 后才会读取新值。切换前先确认云台 `enable_output=false`。不要只改容器中的 `/cfg.yaml`，否则下次重建会丢失。

例如在 PowerShell 中切回旧的 80 Hz 采集请求配置：

```powershell
Copy-Item sentry-rmcs/autaim/profiles/sentry_autoaim_cam.80fps.yaml sentry-rmcs/autaim/sentry_autoaim_cam.yaml
git diff -- sentry-rmcs/autaim/sentry_autoaim_cam.yaml
scp sentry-rmcs/autaim/sentry_autoaim_cam.yaml nuc:~/sentry-rmcs-deploy/autaim/sentry_autoaim_cam.yaml
ssh nuc 'docker restart aa_cam'
```

弹道偏置和 `single`/`multi_ekf` 模式可在 `/autoaim/settings` 热切换。要恢复本快照，可向 `http://<NUC_IP>:18080/api/aim-settings` POST 上述 JSON（2026-09-24 当前 IP 为 `192.168.3.79`）；接口会写入运行时 `/data/autoaim/ballistic_adjust.json`。以后通过页面调出新偏置后，应从 NUC 导出该 JSON 到本目录并单独提交；运行时文件不会自动进入 Git。`enable_output`、台架旁路和临时诊断开关是运行状态，不作为可自动上电的配置快照。

NUC 换网卡或 IP 后，已经运行的 ROS/DDS 进程可能继续使用旧地址。此时重启 `sentry-rmcs` 容器会结束通过 `docker exec -d` 单独启动的 `autoaim_bridge.py`；重启后还需按 `../boot_all.sh` 的步骤恢复自瞄桥。2026-09-24 现场发生过此问题，重启并恢复桥后遥控器 `online=true`。
