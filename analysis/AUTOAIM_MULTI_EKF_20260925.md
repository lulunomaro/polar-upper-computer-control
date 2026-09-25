# 2026-09-25 多板 EKF 第一轮修复

现场反馈：`multi_ekf` 模式跟随慢、容易脱锁，且会甩头。NUC `/tmp/autoaim/tracking_mode` 与网页设置均确认为 `multi_ekf`。现有现场只有一块实体装甲板，因而这轮可以验证单块可见时的多板模式行为，不能验证真实双板同时可见时的几何关联。

静态审计发现：原多板模式在仅一块 3D 板可见时仍运行 11 状态 `RobotModel`；这是之前单板调试确认的弱观测条件。仅有灯条、没有完整板时，`tracker.cpp` 仍将 `robot_stamps` 更新为当前时间，旧 EKF 航迹可以在无校正时持续显示为新状态。超过短丢检窗口后继续预测旧速度和板编号，重捕时容易错误关联。模型输出未与当前 PnP 板方向比较。

本轮候选实现：多板模式仅一块板可见时复用既有直接观测路径，同时保留旧 EKF 状态供短暂遮挡后继续校正；两块或以上有效板可见时运行 EKF。超过 0.25 秒没有完整板观测后，从当前板重新初始化模型。无完整板时不刷新观测时间戳；当 EKF 未收敛或预测板方向与当前 3D 板相差明显时，输出退回直接观测，不将这些帧当作成功锁定的 EKF 输出。切换到另一块远离的板时，不把两块位置低通到中间。`single` 模式有有效 3D 板时的原路径保持不变。

补丁为 `sentry-rmcs/autaim/patches/multi_ekf_recovery_20260925.patch`，基线是 2026-09-25 NUC 容器中的已调校源码，不是原始 Docker 镜像。当前镜像缺少多份此前修复文件，因此 `sentry-rmcs/autaim/overrides/src/` 保存了与镜像不同的最小源码集合。镜像重建后由 `sync_autoaim_overrides_on_nuc.sh` 复制、编译和重启。

验证边界：`colcon build --merge-install --packages-select rmcs_auto_aim_v2` 已通过；该包的 `colcon test` 没有执行实际断言。部署后 `aa_cam` 已重启，`/autoaim` 网页可访问，`multi_ekf` 模式保持启用。两轮现场采集期间云台 `output_active` 始终为 0。

三轮仅有一块实体板的传感器测试归档在 `build_artifacts/autoaim_multi_ekf_single_20260925/`、`build_artifacts/autoaim_multi_ekf_single_repeat_20260925/` 与 `build_artifacts/autoaim_multi_ekf_single_synced_20260925/`，原始 MCAP 保留在 NUC `/data/` 同名目录。前两轮动作与记录通知不同步，不能作为跟踪能力对比：第一轮 2167 条自瞄输出中 82 条有效，有效段约 0.81 秒；第二轮 1972 条中 555 条有效，开头连续约 5.54 秒，之后约 14 秒没有可见装甲板标记。

第三轮先确认录制已启动，再通知现场移动，收到“完成”后结束。约 60.55 秒记录中，板在第 22.9–36.3 秒进入画面；这一约 13.4 秒动作段里，自瞄输出 1329 帧有效，中间只出现约 0.12 秒短缺口。`visible_armors` 有标记的帧 1117/5259，也集中在这段动作时间；前后无人举板时无检测属预期。输出目标 yaw 覆盖约 42.2°，其中一些 10 毫秒采样跳变达约 7°，但发生在快速换向、相邻数帧目标角连续变化时，单靠这份无云台输出日志不能归因为 EKF 甩头。`/sentry/gimbal/state` 在整轮 13196 帧中 `output_active` 均为 0。

真实双板同时可见时的 EKF 几何关联、板切换和有电闭环跟随仍未验证。不能把这三轮单板数据作为多板 EKF 已解决的结论。

## 双板测试未能完成后的参数审计

现场暂时无法把同一目标的两块板同时完整放入画面，故没有可用的双板运动样本。审计确认运行配置来自挂载到 `aa_cam:/cfg.yaml` 的 `sentry_autoaim_cam.yaml`，其中 `attack_window: 60.0`、`window_hysteresis: 0.2`、`attack_preaim: false`；容器源码目录的默认 `executor.yaml`（120°、`attack_preaim: true`）**不是运行配置**。

找到一个确定的开关语义问题：原 `fire_control.cpp` 即便 `attack_preaim=false`，在四板预测的动态窗口内没有候选装甲板时仍选择虚拟窗口边界作为 `attack`，只在射击评估阶段把 `should_shoot` 置为 false。目标转动使窗口收缩时，这会让云台朝虚拟边界跳转，符合现场所说的多板模式甩头风险。现在只有 `attack_preaim=true` 才指向该边界；为 false 时保持预测车体中心并禁止发射，等装甲板重新进入窗口后再选板。单板直观测和符叶路径不受此分支影响。

同时发现 `tracker.cpp` 通过 `robot_models[id]` 访问 `RobotModel`，但后者没有默认构造函数。共享库原先留下未解析的 `RobotModel::RobotModel()` 符号；在仅一块板时直接回退路径会避开这些访问。现已改用 `try_emplace()` 返回的引用和 `.at()` 访问现有模型，重建后用 `nm -D -u` 确认不再有该未解析构造符号。这是多板路径的确定性代码缺陷，独立于 Q/R 调参。

`robot.noise_rotation_angle=1e-4`、`noise_rotation_speed=2e-1`、`noise_observation=40.0` 仍是此前实车调校值。过程噪声在现有 EKF 实现中每次 `predict()` 都加一次，随处理帧率变化；没有真正双板观测与云台输出记录时，无法从单板回退日志辨识更合适的 Q/R 数值，故本轮没有猜测性调参。新中心保持策略需要后续真实双板和有电闭环验证，当前不能宣称多板甩头已消失。

NUC 上重新 `colcon build --merge-install --packages-select rmcs_auto_aim_v2` 通过；独立离线回归 `tests/fire_control_center_hold.cpp` 验证开关关闭时瞄点保持中心且发射标志为 false，开关开启时仍指向预瞄边界。`colcon test-result` 显示该包自带测试数为 0。部署后网页返回 HTTP 200、模式仍为 `multi_ekf`、`/gimbal_controller enable_output=false`。
