# 镜头到小装甲板20cm脱锁：生产single链路只读审查

2026-10-12 16:09 UTC核验：main仍c1b989beff436a71d9839b0413fa7aaf5e4c513b。用户确认小装甲板、镜头起量20cm。部署README固定自瞄源码079a7fe29966fe467630f0c4ab8c3ed075edaad9、默认single；本报告不以研究multi-EKF结果替代该链路，也不把磁盘配置等同此刻热更新运行态。

## 优先排查与已核代码

1. 图像边缘/角点超界：tracker.cpp221–245要求完整四角全部位于image_margin以内。固定079a配置image_margin=10。任何角点越过边带，整块2D板都不纳入tracking。小板模型135mm是灯条角点横向尺寸，56mm是灯条高度，并非整个物理板外壳宽。fx约1722，在20cm正视时粗略横向投影约1160px，占1440px画面大部分；留给横向偏移的量约1cm级。居中小板未必出画，歪斜、横移、灯条边缘或测距参考误差需实际画面验证。精确畸变/姿态仿真由另一实验单独给出。

2. 检测器：原640×640输入对1440×1080按最小比例缩放并留黑边，非640正方形视场截取。配置ROI关闭。原sigmoid置信先>.5，NMS score>.7。近距失焦/曝光饱和/尺度分布可能降低置信或角点质量，但没有真实该时刻图像与分数，不能确诊，也不能凭相机机身型号推断镜头最近对焦距离。需要镜头/对焦状态或实际清晰度信息。

3. PnP姿态剔除：RobustPnpSolution使用IPPE，z<=0剔除、背面剔除，并对Odom pitch强制普通板+15°附近±40°。这个剔除在fixed_normal_pitch=false时仍执行；该选项只影响随后优化。因此完整2D检测仍可因手持大倾斜或相机/IMU姿态误差变成无3D。普通平板0°本身在允许范围内，不能说20cm必触发。此处未见固定0.20m最小距离门。

4. single保锁语义：有当前stored.armor3ds时直接track_direct；无当前有效3D时不会因tracker.timeout_seconds=1.5就保持旧direct状态，末尾会清direct缓存。短失锁由桥补偿，默认loss_hold_sec=.30，最多loss_coast_sec=.15；超过后tracking=false/search。0.2s参数是direct平滑/速度估计时间边界，不是20cm距离限制。

5. 桥/云台：桥只检查有限方向及MIN_HORIZ=1e-6，没有20cm硬距离门。反馈过期则stale_feedback，不发送旧命令；云台TargetGate默认.30s检查tracking/valid/角度范围。机械越界会故障锁存停输出；接近行程边界会减速。其表现可被用户称为“不跟”，但若上游control仍为真，应归为执行/安全链路，不应改检测器掩盖。当前隔离云台完整外参尚未验证，不改轴向、限位或安全门。

## 最小可区分证据

同一脱锁时刻需要原画面和以下已有字段，不需要先改参数：
- tracker observations：no_detection、filtered、pnp_missing、last_raw2d、kept2d、kept3d；rejected：color/genre/margin_band/clipped。
- 桥diagnostic：accept、hold_loss、hold_glitch、hold_reacq、bad_frame、stale_feedback，以及control方向。
- 云台：tracking请求、aim_mode、output_active及“自瞄目标不可用(stale/not_tracking/invalid/out_of_range)”或“Outside travel limits”日志。

判读：无框/no_detection增长先查成像与检测；raw2d存在但margin/clipped增长查四角；kept2d有但pnp_missing增长查PnP姿态/标定；control有效而active假或故障则查云台反馈/限位。仅延长保锁或降低置信不能代替定位。

## 精确来源

- https://github.com/lulunomaro/polar-upper-computer-control/blob/079a7fe29966fe467630f0c4ab8c3ed075edaad9/sentry-rmcs/rmcs_ws/src/rmcs_auto_aim_v2/src/kernel/tracker.cpp#L221-L245
- https://github.com/lulunomaro/polar-upper-computer-control/blob/079a7fe29966fe467630f0c4ab8c3ed075edaad9/sentry-rmcs/rmcs_ws/src/rmcs_auto_aim_v2/src/utility/math/solve_pnp/pnp_solution.cpp#L122-L166
- https://github.com/lulunomaro/polar-upper-computer-control/blob/079a7fe29966fe467630f0c4ab8c3ed075edaad9/sentry-rmcs/rmcs_ws/src/rmcs_auto_aim_v2/config/config.yaml
- https://github.com/lulunomaro/polar-upper-computer-control/blob/c1b989beff436a71d9839b0413fa7aaf5e4c513b/sentry-rmcs/ros2_ws/src/sentry_tuner/sentry_tuner/autoaim_bridge.py#L191-L223
- https://github.com/lulunomaro/polar-upper-computer-control/blob/c1b989beff436a71d9839b0413fa7aaf5e4c513b/sentry-rmcs/camera-gimbal/axis_calibration/commissioning/controller_source/sentry_control/src/gimbal_controller_node.cpp#L1223-L1292

本阶段只有源码/配置审查和粗略几何推断，没有运行真实相机或仿真，也没有确认根因。现有已上传真实数据没有明确标注这次20cm脱锁，不能把旧10°电机探测当作本次复现。
