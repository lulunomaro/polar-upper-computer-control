# S3 假目标模型与真实 CommandFilter 仿真

生成时间：`2026-09-22 05:20:56`  
数据：`11` 段，`915.7 s`，`21013` 个有效相邻差分（`21214` 个 ctrl>0.5 帧）；真实桥：`C:\Users\lulu\Desktop\claude\openzenuicodexver\polarbearrobostander\sentry-rmcs\ros2_ws\src\sentry_tuner\sentry_tuner\autoaim_bridge.py`

## 结论摘要

- 原始跳变统计复现：`>15°=272`、`>30°=58`、`>90°=6`。0.2 s 内连续跳变合并后得到 **172 个假方向 episode**；mission-time 发生率 **11.27/min**，有效跟踪时间条件发生率 **49.1/min**。
- episode 丢锁耦合 **82.0%**；幅度中位/p90/p99=22.6/44.7/170.1°；持续中位/p90=130/438 ms。
- 真实 `CommandFilter` 门槛：glitch `68.8°/0.25s`、重捕 `45.8°/0.40s`。30~69° 假方向会直接进入普通跟踪路径。
- 100% 发生率下，按单个上游 episode 定义的 >30° 甩出概率 **35.2%**；对应模拟命中率 **3.91/min**，连续甩出段合并后为 **2.76/min**。降到 70/50/30% 时 episode 命中率分别为 **2.63/1.86/1.08/min**。以 episode 命中率 `<1/min` 为准，需要压到原值的 **约 27.8%**。
- `timeout 1.5→0.5`：经验重捕样本保留率由 **77.3%** 降到 **47.0%**；`>30°` stale error 从 **210.8/1000** 降到 **81.1/1000**（-61.5%），`>90°` 从 **37.8/1000** 降到 **10.8/1000**（-71.4%）。
- 但即使 `CommandFilter` 已生效，模拟仍有 >90° 输出：100% 时 **0.103/min**，30% 时 **0.020/min**，并非 0。因此不能把“配置降频”当成“90° 已消除”。
- 结论：配置改动只能降频/缩短陈旧状态寿命，不能给错误关联加边界。只要 `RobotModel::correct()` 仍按最小像素误差强选锚，单次高置信度假目标仍可污染 EKF；要“消掉”突然 90°，必须补上游关联门控。

## 1. 假方向事件统计

| 幅度区间 | episode 数 | 占比 | 1s 内丢锁 | 持续 p50 | 持续 p90 |
|---|---:|---:|---:|---:|---:|
| [15,30)° | 124 | 72.1% | 77.4% | 155 ms | 488 ms |
| [30,60)° | 38 | 22.1% | 92.1% | 85 ms | 216 ms |
| [60,90)° | 4 | 2.3% | 100.0% | 40 ms | 54 ms |
| [90,181)° | 6 | 3.5% | 100.0% | 111 ms | 200 ms |

幅度中位/p90=22.60/44.69°；持续中位/p90=130/438 ms；丢锁延迟中位=240 ms；丢锁时长中位=160 ms。

间隔分布：

| subset         |   n_intervals |   mean_s |   p10 |   p25 |   p50 |   p75 |   p90 |   p95 |    p99 |
|:---------------|--------------:|---------:|------:|------:|------:|------:|------:|------:|-------:|
| all            |           163 |    1.900 | 0.272 | 0.370 | 0.780 | 2.690 | 4.874 | 5.557 |  9.677 |
| loss_within_1s |           132 |    2.311 | 0.290 | 0.370 | 0.975 | 3.200 | 5.484 | 6.166 | 12.430 |

### 可复现参数化模型

事件到达用 Poisson；幅度为 `90° 以下 lognormal + >90° 观察尾样本` 混合；持续时间为 `单帧概率 + 长尾 lognormal`。参数如下：

```text
episode_rate_mission = 0.187826  # 1/s: episode count / sum of CSV wall time
episode_rate_tracking = 0.818541  # 1/s: episode count / ctrl>0.5 valid time
episode_rate_mission_per_min = 11.2696  # 1/min: operational episode rate
episode_rate_tracking_per_min = 49.1125  # 1/min: conditional while locked
p_loss_within_1s = 0.819767  # probability: episode followed by ctrl loss within 1 s
p_amplitude_tail_gt90 = 0.0348837  # probability: mixture tail probability
amplitude_ordinary_lognormal_mu = 3.19066  # log(deg): lognormal mixture component, A<=90 deg
amplitude_ordinary_lognormal_sigma = 0.363199  # log(deg): lognormal mixture component, A<=90 deg
amplitude_tail_min = 103.311  # deg: observed >90 deg tail
amplitude_tail_max = 178.598  # deg: observed >90 deg tail
p_single_frame_duration = 0.0174419  # probability: duration <=21 ms
duration_long_lognormal_mu = -1.93347  # log(s): duration >21 ms
duration_long_lognormal_sigma = 0.929101  # log(s): duration >21 ms
loss_duration_lognormal_mu = -1.15169  # log(s): first contiguous ctrl-off gap after loss-associated episode
loss_duration_lognormal_sigma = 1.31919  # log(s): first contiguous ctrl-off gap after loss-associated episode
reacq_gap_lognormal_mu = -0.756179  # log(s): gap between valid tracking segments
reacq_gap_lognormal_sigma = 1.319  # log(s): gap between valid tracking segments
stale_error_law_intercept = 2.88706  # log(deg): log(E_deg)=intercept+slope*log(T_s)+N(0,sigma)
stale_error_law_slope = 0.304611  # dimensionless: fitted exponent of loss gap
stale_error_law_sigma = 1.37426  # log(deg): lognormal residual sigma
```

## 2. 真实 CommandFilter 甩出仿真

每个强度 150 次、每次 120 s，步长 2.0 ms（500 Hz）。甩出定义为 `tracking=true` 且输出 yaw 相对健康目标偏移 >30°。

| 上游假目标率 | 模拟事件/min | >30° episode 命中/min (95% CI) | 连续甩出段/min | 命中概率 | >30° 峰值 p50/p90 | >90° episode 命中/min |
|---:|---:|---:|---:|---:|---:|---:|
| 100% | 11.11 | 3.907 [1.000,7.000] | 2.763 | 35.2% | 35.0/43.8° | 0.103 |
| 70% | 7.76 | 2.627 [0.500,5.500] | 1.890 | 33.8% | 35.6/44.1° | 0.067 |
| 50% | 5.62 | 1.857 [0.000,4.138] | 1.357 | 33.0% | 35.1/43.2° | 0.050 |
| 30% | 3.25 | 1.083 [0.000,3.500] | 0.780 | 33.4% | 34.5/42.5° | 0.020 |
| 10% | 1.12 | 0.333 [0.000,1.500] | 0.280 | 29.7% | 35.0/44.6° | 0.013 |
| 5% | 0.58 | 0.177 [0.000,1.000] | 0.147 | 30.6% | 35.9/44.5° | 0.003 |

以“单 episode 命中率 `<1 次/min`”为目标，扫描内插需要降到原 episode 率的 **27.8%**；若按连续甩出段则为 **37.6%**。30% 点约为 **1.08/min**，没有可靠余量；工程上应按 ≤20~25% 设计，或直接加关联门控。

## 3. timeout_seconds 1.5→0.5

重捕样本来自相邻有效跟踪段：`gap=t_start-t_prev_end`，`err` 为重捕方向相对丢靶前方向的角差。经验回放直接保留实机条件分布；bootstrap 按拟合 lognormal loss-gap 重采样。

| 方法 | 窗口 | 保留模型比例 | 条件 p50 | 条件 p90 | 边际 >30°/1000 | 边际 >90°/1000 |
|---|---:|---:|---:|---:|---:|---:|
| empirical_event_replay | 1.5s | 77.3% | 9.0° | 49.4° | 210.8 | 37.8 |
| empirical_event_replay | 0.5s | 47.0% | 0.0° | 25.0° | 81.1 | 10.8 |
| bootstrap_event_model | 1.5s | 81.1% | 9.9° | 67.7° | 257.7 | 74.4 |
| bootstrap_event_model | 0.5s | 51.9% | 0.2° | 46.6° | 164.8 | 47.4 |
| fitted_error_law | 1.5s | 81.1% | 8.2° | 63.0° | 215.0 | 64.4 |
| fitted_error_law | 0.5s | 51.9% | 0.9° | 35.3° | 117.1 | 32.0 |

说明：`timeout` 只决定模型是否还在。窗口越短，越少重捕复用旧 EKF；但窗口内仍可能带大误差复活，所以是概率削减，不是门控。

## 4. 为什么配置改动不够

- `_refs/RMCS/rmcs_ws/src/rmcs_auto_aim_v2/src/kernel/tracker.cpp:229-243` 在 `timeout_seconds` 到期前保留旧模型；`:349-360` 先 `predict(dt)` 再直接 `correct(...)`。
- `_refs/RMCS/rmcs_ws/src/rmcs_auto_aim_v2/src/module/tracker/model/robot.cpp:542-571` 的 Step 1 只取四角点平方误差和最小者；没有最大关联误差阈值，也没有使用 `Armor2d::confidence`。
- `_refs/RMCS/rmcs_ws/src/rmcs_auto_aim_v2/src/module/detector/armor_detection.cpp:65-75` 的 `min_confidence/score_threshold` 只减少低分检测；一旦错误候选通过 detector，它仍可能成为全局最小误差 anchor。
- `image_margin` 只裁边；`noise_vx/vy`、`noise_rotation_speed` 改变 EKF 权重/平滑，不改变“必须选一个 anchor”的控制流。
- 关闭 `dangerous_fallback` 和接入裁判 ID 消除敌我颜色大错，但不能消除同色目标、错误装甲板或 stale state 的重捕错误。

必须补的上游门控：

1. `RobotModel::correct()` 增加归一化重投影误差上限 + confidence 下限；超门控直接 `return`，不更新 EKF。
2. 重捕/换靶要求同一板位连续 2~3 帧一致，拒绝单帧最小误差锚定。
3. stale 模型超过 `timeout_seconds` 必须 erase/reinit，禁止 predict 后用新错误观测续接；记录 prediction innovation。
4. 桥侧 glitch/reacq 保留作最后护栏；增加门控拒绝次数、stale 预测误差、重捕确认失败计数作回归指标。

**最终判定：只靠当前配置改动，不能证明或保证“突然转 90°”消失。** 扫描显示 >30° 甩出要稳定 `<1/min` 至少需把上游假目标率压到约 20~25%；90° 大跳变仍需上游关联门控才能从根上消除。
