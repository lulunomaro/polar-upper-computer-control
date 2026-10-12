# 当前小云台部署：079a7fe（2026-10-12）

本配置用于轻量小云台，当前 C 板 `D4-B14D-9BA6-62BD-82C8-8C87-0F94`，
用户已报告倒置安装。它不修改哨兵配置，也不沿用旧 C 板的自动选择。

生产源码固定为 `079a7fe29966fe467630f0c4ab8c3ed075edaad9`，对应仓库
`guarded-fixed-079a7fe`。研究分支之后的提交没有更改生产自瞄源码；其实验
候选也没有被证明总体优于基线。采用这版不能称为“总体性能最好”或实机命中率认证。

## 已部署内容

- 独立镜像 `polarbear/rmcs-autaim:079a7fe-20261012`，在 NUC 实际重建自瞄
  ROS 包，包括 detector、tracker、fire-control 和组件；保留原镜像作为回退。
- 原生 640×640 模型及其匹配配置，相机请求/实际处理约 40 FPS。
- 最新桥的 XYZ 陀螺仪顺序修复、单板短暂丢检补偿，默认 `single` 模式。
- 网页设置可以热切换 `single` / `multi_ekf`，已验证切换文件和持久配置一致。
- ROS domain 43，CAN1 的 yaw ID1/pitch ID2；只运行 bridge、imu、gimbal，
  不运行底盘、拨弹或发射控制器。Python 预览桥强制发射请求为 false。
- 固定当前板序列号，输出关闭、两轴输出符号为 0。旧中位/行程只作为旧
  记录保留，不能认为换板倒置后已经重新验证。

界面：`http://10.24.5.100:18080/autoaim`。坐标标定完成前，网页开启输出
请求仍被拒绝；模式和偏置保存在本小云台的 `data/current_board/`，不写哨兵数据。

## 验证范围

详见 `verification.json` 和 `ctest.log`。25 项 CTest 中 23 项通过，包括
模型尺寸和新追踪/控制契约。`test_model_infer` 与 `test_solve_pnp` 因没有
上游图片资源失败；资源 URL 返回 HTTP 403，不能将这两项计为通过。
模型使用真实相机进行了 GPU 推理，RTSP 解码得到 1440×1080 实时画面。
当前画面没有装甲板，因此没有验证实际锁靶、跟随或命中率。

启动后已查询参数确认输出为 false、两轴符号为 0、板序列号与布局正确，
日志显示 active=0、armed=0。原哨兵 YAML、桥和云台二进制基线哈希仍一致。

## 在该 NUC 重新启动

```bash
bash camera-gimbal/deployment_20261012/start.sh
```

脚本验证板序列号和镜像标签，停止原哨兵容器，重建小云台容器使输出回到
关闭状态。它不启用电机动作。`autaim/boot_all.sh` 也会拒绝用哨兵参数启动
这块板，避免重启再次混用。

构建上下文、原配置备份、完整构建/测试日志保存在 NUC：
`camera-gimbal/deployments/079a7fe-20261012/`。
原 `aa_cam` 容器及回退镜像 `polarbear/rmcs-autaim:pre-079a-20261012` 保留，
不要直接启动它们驱动这块小云台。
