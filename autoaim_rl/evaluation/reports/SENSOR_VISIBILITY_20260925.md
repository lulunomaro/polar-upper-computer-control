# harness 在测"相机看不见的板"（2026-09-25 第二处内容级 train≠eval）


> **口径说明（2026-09-25 补）**：本文里的 MuJoCo 绝对数字是**当轮口径**——当时 harness 的传感器默认不丢帧，而 twin 的训练分布有 2% 丢帧。此后 `run_scenario` 默认对齐到训练配置（丢帧 2% + burst 1–4），**结论未变**（§22 仍只剩 Static 一行超预算，gap −0.338 → −0.311），绝对值请以最新的 `sim2sim_acceptance_best_actor.json` 与 `engine_difference_report.json` 为准。

## 1 发现

共享传感器 `perception/virtual_pnp.py::VirtualPnPSensor._measure` 只按"在画面内 + 距离 ≤ 12 m"过滤，
把四块装甲板**全部**发出来；`simsim_mujoco/sim2sim_eval.py` 再取 `max(dets, key=confidence)`。可是四块板
到枪口的距离几乎相同，而 `conf = clip(1 - range/12, …)` 又被一个噪声因子缩放，于是**排名由噪声决定，
选择近似随机**——包括选中环的另一侧、法线背对相机的那块。

实测（`scripts/probe_harness_plate_selection.py`，2 s、30 Hz、5 m、种子 0）：

| 自转 | 帧数 | 与"最正面那块"一致 | 测到 twin 判为不可见的板 | 选中板 facing 中位 |
|---|---|---|---|---|
| 0 rad/s | 200 | 61.5% | **38.5%** | 1.00 |
| 10 rad/s | 200 | 51.0% | **28.5%** | 0.70 |
| 20 rad/s | 200 | 53.0% | **25.5%** | 0.71 |

（选中板的 facing 最小值是 **−1.00**，即正背对相机。）

twin 与机器人侧适配器用的是同一份定义 `common/measurement_model`：只认 `facing > 0.3` 且在 12 m 内的板，
并取最正面的那块（真检测器能看到的东西）。**harness 是唯一没读这份定义的消费者。**

## 2 修法

把可见性门放进共享传感器本体（一个定义、三个消费者都读），而不是在 harness 里再抄一遍：

```python
normal = np.array([math.cos(float(yaws[i])), math.sin(float(yaws[i])), 0.0])
facing = float(normal @ (-rel_world / max(true_range, 1e-9)))
if true_range > MAX_PLATE_RANGE_M or facing <= FACING_COS_THRESHOLD:
    continue
```

修完探针：不可见帧 **38.5% / 28.5% / 25.5% → 0%**（剩下的"不一致"是两块板都合格时的并列，不是背面板）。
同时修正了 `tests/test_phase5_virtual_pnp.py` 里把 `yaw=0`（法线朝 +x、其实是**背面**）当作"正对相机"的旧
约定，并新增 `test_a_plate_whose_back_faces_the_camera_is_not_measured` 钉住这条规则。

## 3 效果（§22 十二行表，同协议：ring_track、far 0.25、3 种子 × 6 s、5 m）

只比较"传感器门"这一处（表的前一版已含基座与拍子两处修复）：

| 行 | MuJoCo（无门） | MuJoCo（有门） | Δ |
|---|---|---|---|
| Static | 0.290 | **0.920** | +0.630 |
| Translation | 0.321 | 0.363 | +0.042 |
| 5 rad/s spin | 0.440 | 0.449 | +0.009 |
| 10 rad/s spin | 0.567 | 0.467 | −0.100 |
| 15 rad/s spin | 0.475 | 0.402 | −0.073 |
| 20 rad/s spin | 0.424 | 0.495 | +0.071 |
| Spin + move | 0.395 | 0.376 | −0.019 |
| Spin reversal | 0.415 | 0.459 | +0.044 |
| PnP dropout 10% | 0.371 | 0.469 | +0.098 |
| High latency 120 ms | 0.441 | 0.489 | +0.048 |
| Low bullet speed 18 m/s | 0.388 | 0.456 | +0.068 |

静态之所以涨得最猛（+0.63）而自转行有涨有跌，是因为旧数字里混着"随便瞄哪块板、弹道都会穿过环"的运气：
静态目标上 coast 项≈0，对着背面板修正纯属错误；自转行里那点运气有时反而盖住了别的误差。

§37 的 `mujoco_eval.json`（同一次验收重跑，6 s × 3 种子 × 5 m × ring_track）：

| 自转 | 0 | 5 | 10 | 15 | 20 |
|---|---|---|---|---|---|
| 旧 hit | 0.722 | 0.530 | 0.526 | 0.466 | 0.439 |
| 新 hit | **0.920** | 0.450 | 0.470 | 0.408 | **0.490** |
| 旧/新 平均瞄准误差 | 2.82 / **1.87** | 3.34 / 3.26 | 3.23 / 2.97 | 3.21 / 2.86 | 3.36 / **2.84** |

## 4 判决变化

修完后 §22 的 11 行可对照里 **11 行全部是 twin 更差**（此前方向是乱的），按配置预算 0.15 有 **3 行超**：
`Static −0.377`、`Translation −0.303`、`Spin + move −0.226`。也就是说：三处内容级缺陷修掉之后，**孪生不再
比 harness 乐观，而是处处更悲观**——这更像"训练分布比评测更狠"，而不是"策略跨引擎掉下来"。

## 5 距离轴（已量化，开关已就绪）

twin 侧距离按训练桶采样（`far_frac 0.25`：四分之三环境 log-uniform 0.4–7.7 m，四分之一 7.7–12 m），而 §22 的 MuJoCo 列一直只跑 **5 m**。验收脚本自己的 help 就写着这样两列"不再是同一个问题"。

按训练桶的分位数（0.655 / 1.755 / 4.703 / 9.612 m，均匀平均即 75 %/25 % 的桶权重）实测：

| 行 | 5 m 单点 | 训练桶分位数 | Δ |
|---|---|---|---|
| Static | 0.920 | **0.881** | −0.039 |
| 10 rad/s spin | 0.470 | **0.349** | **−0.121** |

也就是说 5 m 单点让 MuJoCo 在自转行上**偏乐观约 0.12**——足以改变该行的胜负（10 rad/s 的引擎差从 −0.070 变成 +0.049）。这个偏差不能留在正式表里。

机制已经做好并可复现：`scripts/sim2sim_acceptance_table.py --distance-mix` 会按 twin 的 base/near/far 三个桶的 log-uniform 分位数自动生成距离表（`distance_mix()`，`tests/test_sim2sim_gap_gate.py::test_the_distance_mix_reproduces_the_twin_bucket_mix` 钉住），`final_verdict.py --distance_mix` 透传，解析出的距离表写进产物 `scored_with.mujoco_distances`。整表已按这个协议重跑（4 距离 × 3 种子 × 11 行 × 2 策略，约 100 分钟）：**11 行可对照里只剩 2 行超预算**（`Static −0.338`、`Spin + move −0.200`），另有 **4 行反过来是 twin 更好**（10 rad/s +0.041、15 rad/s +0.107、反转 +0.050、高延迟 +0.087）。产物 `scored_with.mujoco_distances = [0.655, 1.755, 4.703, 9.612]`。（这两个数组随后又被两处修复取代——评估侧的移动板命中判定与 Static 行的距离拆解；当前判决见 §22 表：只剩 `Static −0.338` 一行超预算，其余 10 行都在 ±0.07 内。）

## 6 复现

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY scripts/probe_harness_plate_selection.py            # 不可见帧应为 0%
$PY -m pytest tests/test_phase5_virtual_pnp.py -q
$PY simsim_mujoco/sim2sim_eval.py --policy onnx --onnx exports/actor.onnx \
    --spins 0 5 10 15 20 --seconds 6 --seeds 0 1 2 --base_lead ring_track
```
