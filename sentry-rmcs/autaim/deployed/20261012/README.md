# NUC aa_cam 实际部署快照

2026-10-12 已通过 SSH 连接 NUC `10.24.5.100`，完成只读导出。
本目录的 `aa_cam.tar.gz` 来自实际容器，区别于 `../../OFFLINE_SOURCE_BUNDLE.md`
描述的本地恢复版。压缩包 SHA256 已核对，371 个逐文件哈希全部通过。

完整 `/ws/src` 在压缩包中，包含 9 个 ROS 包、实际模型和海康 SDK 库及其
符号链接；仅排除了嵌套 Git 元数据和 Python 缓存。源码原始字节保持不变。
原本本地恢复树没有实际部署的 `sentry_msgs` 包和 `shenzhen-0526-416.onnx`，
以这个包为实际部署版本的依据。

```bash
sha256sum -c aa_cam.tar.gz.sha256
mkdir -p extracted
tar -xzf aa_cam.tar.gz -C extracted
# extracted/aa_cam_20261012T105453Z.JzUVrR/ws/src 是完整部署源码。
```

- `config/`：相机 executor、tracker 源码/安装配置、哨兵安装配置。
- `runtime/tracking_mode`：实际读取值为 `multi_ekf`。
- `runtime/ballistic_adjust.json`：实际持久配置，模式为 `multi_ekf`，两轴偏置均 0°。
- `container.json`：实际镜像 ID、启动命令和挂载信息。
- `manifest.json`：导出时间、捕获结果、逐文件哈希和符号链接清单。
- `hardware_note.json`：当前 C 板的序列号以及用户报告的倒置安装状态。

源码配置、安装 tracker 配置、相机 executor 配置与当前仓库对应 YAML 一致。
实时热更新的 ROS 参数未导出；查询云台参数时 CLI 返回 `Node not found`，
虽然容器里可见云台节点进程，因此本记录不能证明当前输出开关状态。
导出过程未重启容器、修改控制参数或进行电机动作测试。

当前 C 板序列号为 `D4-B14D-9BA6-62BD-82C8-8C87-0F94`，用户报告 C 板
倒置。具体旋转轴、所属硬件配置和 IMU 坐标变换仍待核对，不能将倒置直接
理解为两轴电机控制符号取反。

这些记录只证明文件来源与完整性，没有进行完整工程编译、端到端跟随或命中率测试。
