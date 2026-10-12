# RMCS 自瞄完整源码交接（2026-10-12）

补充：NUC 已于同日恢复连接，真实部署包已保存在
[`deployed/20261012/`](deployed/20261012/README.md)。需要核对实际部署版本时
优先使用该目录中的 `aa_cam.tar.gz`；以下说明仍用于区分本地恢复版的来源。

NUC 当前关机。本次提供的是 **本地恢复版**，不是当天从 `aa_cam:/ws/src`
导出的部署快照。不要据此声称部署版本一致、完整工程已编译或命中率已验证。
另一位 agent 汇报的 35 项 C++ 回归测试，不等于端到端命中率测试。

## 文件位置与来源

- `../rmcs_ws/src/`：本地 `_refs/RMCS/rmcs_ws/src` 的完整包树，去掉嵌套 Git
  元数据、缓存和海康 SDK 动态库；保留头文件、模型、描述资源和许可证。
  SDK 动态库在 Docker 构建时由现有 MVS 安装步骤补齐。
- `overrides/src/` 中 11 个文件已覆盖到完整树中；算法配置使用
  `autoaim_config.yaml`，网页资源使用 `streamer/` 里的版本。
- `offline_source_manifest.json`：本地参考库提交号、原文件/最终文件 SHA256、
  覆盖清单、排除清单和验证范围。本地参考库含原有修改，不能仅凭提交号复原。
- `runtime/tracking_mode`：内容 `single`，离线测试的默认模式文件。
- `runtime/tracking_mode.multi_ekf`：内容 `multi_ekf`，多板测试模式文件。
- `runtime/ballistic_adjust.json`：已保存的 2026-09-24 单板配置；不是 NUC
  最新临时参数。哨兵和小云台的配置分别保留在原目录，不能互换。

实际读取路径是 `/tmp/autoaim/tracking_mode`，不是 ROS 参数文件中的一个
同名键。网页会从桥的 `tracking_mode` 参数同步这个文件。缺失或非法内容
在现有 tracker 中回退到 `single`。两个离线模式文件仅用于明确复现。

## 离线检查与构建

从仓库根目录运行：

```bash
python3 sentry-rmcs/autaim/tools/verify_offline_sources.py
docker build -f sentry-rmcs/docker/Dockerfile.autaim \
  -t polarbear/rmcs-autaim:offline-20261012 sentry-rmcs
```

Dockerfile 使用最终源码和覆盖集，不再向这些文件重复应用历史补丁。
构建仍需联网获取 ROS、OpenVINO 和 MVS；这次 Windows 环境没有 Docker/ROS，
因此没有实际执行完整构建。镜像构建也不等于实机跟随或命中率测试。

在已有测试容器里切换算法模式（不会开启电机）：

```bash
docker cp sentry-rmcs/autaim/runtime/tracking_mode.multi_ekf \
  aa_cam:/tmp/autoaim/tracking_mode
```

容器需要已创建 `/tmp/autoaim`。在实际部署链里应通过网页/桥同步模式，
避免桥随后覆盖手工复制的文件。

## NUC 开机后取得真正的部署快照

在 NUC 宿主机运行下面脚本，容器停止时也能 `docker cp`，不需要启动云台：

```bash
bash autaim/tools/export_deployed_autoaim.sh /home/spark/autoaim-handoff
```

它导出 `aa_cam:/ws/src`、源码/安装配置、`/cfg.yaml`、模式文件、桥的持久
配置和容器身份/挂载信息，再生成压缩包、逐文件哈希与缺失项报告。
没有拿到运行时模式会明确记录 `missing`，不会用离线默认值冒充实测值。
离线包不能提供运行中热更新的 ROS 参数；如需这些参数，必须另行读取。
