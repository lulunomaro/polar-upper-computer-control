# §22 两列的距离不是同一个问题（2026-09-25）

## 缺陷

`sim2sim_acceptance_table.py` 的两列在**同一行里采的不是同一组距离**：

* twin 列：每个环境按训练分布**连续**抽距离——`distance_m = (0.4, 7.7)` 对数均匀，另有 `far_frac=0.25`
  的环境抽 `far_range_m = (7.7, 12)`；
* MuJoCo 列：`distance_mix(0, 0.25)` 只给 **4 个分位点** `[0.655, 1.755, 4.703, 9.612]`，一个点一次 run、
  等权平均。

权重（75 % / 25 %）是对的，但 4 个点盖不住 twin 响应曲线的形状：twin 在**贴脸区**（0.4–0.65 m）自己的
解析基座只有 **0.323**（0.471 m）到 0.878（0.655 m），而网格的最低点是 0.655 —— 整个最难的一段被跳过。
所以"twin 比 MuJoCo 差 0.14"里，有一部分是**两列在问不同的距离**。

## 实测（Static 行，Δ≡0 解析基座 / RL 策略）

| 采法 | twin 基座 | twin RL | harness 基座 | harness RL |
|---|---|---|---|---|
| twin 自抽（旧口径） | 0.762 | 0.668 | – | – |
| twin 打 4 点网格 | 0.826 | 0.709 | 0.902 | 0.854 |
| twin 打 12 点网格 | 0.785 | 0.695 | 0.903 | （未跑） |

harness 对网格粗细**不敏感**（baseline：4 点 0.903、12 点 **0.904**，1681 发），twin 却从 0.762（自抽）
变到 0.826（4 点）——差异不是"harness 乐观"，而是两列在问不同距离的问题。

twin 逐点（默认 DR，200 步 × 3 种子 × 128 环境；12 点网格是它自己分布的分位数）：

| 距离 m | 0.471 | 0.655 | 0.910 | 1.263 | 1.755 | 2.438 | 3.386 | 4.703 | 6.533 | 8.291 | 9.612 | 11.145 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 基座 | 0.323 | 0.878 | 0.990 | 0.982 | 0.959 | 0.923 | 0.887 | 0.839 | 0.767 | 0.693 | 0.629 | 0.550 |
| RL | 0.297 | 0.604 | 0.804 | 0.884 | 0.909 | 0.904 | 0.875 | 0.818 | 0.733 | 0.603 | 0.503 | 0.407 |

harness baseline 在同 4 点：1.000 / 0.993 / 0.916 / 0.700。

## 修法

* `scripts/sim2sim_acceptance_table.py --twin-on-grid`：twin 也**逐点打同一网格**、等权平均
  （`twin_on_grid` 原理见该函数 docstring），协议写进 `scored_with.twin_on_grid`；
* `scripts/final_verdict.py --twin_on_grid` 转发给 §22 表，保证裁决与表同协议；
* 训练分布口径（连续抽距离）的数字仍留在 `eval_best_actor.json` / `robustness_report.*`，§22 表从此
  明确是"**同一距离网格上的引擎差**"。

重跑（`--distance-mix --twin-on-grid --mujoco_seconds 6`）后的 §22，预算 |gap| ≤ 0.15：

| 行 | twin | MuJoCo | gap | | 行 | twin | MuJoCo | gap |
|---|---|---|---|---|---|---|---|---|
| Static | 0.709 | 0.854 | **−0.146** | | Spin reversal | 0.393 | 0.351 | +0.042 |
| Translation | 0.059 | 0.090 | −0.032 | | PnP dropout 10% | 0.387 | 0.362 | +0.025 |
| 5 rad/s | 0.371 | 0.347 | +0.024 | | High latency 120 ms | 0.578 | 0.437 | +0.142 |
| 10 rad/s | 0.377 | 0.355 | +0.022 | | Low bullet speed | 0.390 | 0.357 | +0.033 |
| 15 rad/s | 0.454 | 0.400 | +0.054 | | Spin + move | 0.152 | 0.227 | −0.075 |
| 20 rad/s | 0.449 | 0.432 | +0.017 | | High inertia | 0.363 | – | 仅 twin |

**`scripts/check_sim2sim_gap.py` → exit 0，11 行全部在预算内（第一次）。**

## 余量与诚实说明

* Static 只比预算小 **0.004**、High latency 只小 0.008 —— 这个绿**不稳健**，换种子/换网格点就可能在边界两侧。
* twin 的策略修正在 Static 仍是**负收益**：基座 0.826 → RL 0.709（−0.117），harness 是 0.902 → 0.854
  （−0.048）。twin 该行的特权瞄准天花板是 oracle **0.770**（旧口径，见 `FINAL_VERDICT.md`：自抽距离、
  Δ≡0 基座 0.762 与它几乎相等），所以基座这一侧已经没什么可挖的；要买余量只有重训
  （A2/C1b/A3，等你拍板），目标是把 Static 的修正做成不打折（≥0.82）。
* 这一行曾经是 −0.311：上一轮的 tracker 缺陷贡献 +0.125（`RING_TRACK_RATE_20260925.md`），本轮的距离
  网格贡献 +0.040，剩下的 −0.146 是**同距离下真实的引擎差**（基座 0.826 对 0.902）。
* **同类不对称已一并修掉（2026-09-26）**：`eval_checkpoint.py --twin_on_grid` 让 §19 评测包的 twin 列
  也逐点打同一网格（`final_verdict.py` 已转发），`scored_with.twin_on_grid` 记录协议。重跑后
  `sim2sim_report.md` 的三行 gap 从 +0.061 / −0.006 / +0.034 变成 **+0.021 / −0.012 / −0.013**，
  且 §19 的 A/B/Z/E 基线表同口径（Static：A 0.826、B 0.847、E 0.826、policy 0.709、pol_d0 0.826）。

## 复现

```powershell
$PY = .venv-isaaclab\Scripts\python.exe
$PY scripts/sim2sim_acceptance_table.py --checkpoint checkpoints/best_actor.pt --onnx exports/actor.onnx `
    --base_lead ring_track --far_frac 0.25 --mujoco_seconds 6 --distance-mix --twin-on-grid `
    --out evaluation/reports/sim2sim_acceptance_best_actor.md
$PY scripts/check_sim2sim_gap.py         # exit 0
# 细网格敏感性（12 点，twin 侧 45 s；harness 侧每点 3 种子 x 6 s）：

$PY -c "import sys; sys.path.insert(0,'scripts'); from sim2sim_acceptance_table import distance_mix; print(distance_mix(0.0,0.25))"
```
