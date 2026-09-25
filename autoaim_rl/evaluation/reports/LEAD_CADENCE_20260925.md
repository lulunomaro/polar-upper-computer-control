# 基座前导的第三处 train≠eval：MuJoCo harness 在非新帧 tick 上把 `lead` 清零（2026-09-25）


> **口径说明（2026-09-25 补）**：本文里的 MuJoCo 绝对数字是**当轮口径**——当时 harness 的传感器默认不丢帧，而 twin 的训练分布有 2% 丢帧。此后 `run_scenario` 默认对齐到训练配置（丢帧 2% + burst 1–4），**结论未变**（§22 仍只剩 Static 一行超预算，gap −0.338 → −0.311），绝对值请以最新的 `sim2sim_acceptance_best_actor.json` 与 `engine_difference_report.json` 为准。

## 1 发现

`simsim_mujoco/sim2sim_eval.py` 的 `run_scenario` 里，`lead = np.zeros(3)` 每个控制拍都执行一次，而
**重新计算**它的分支写在 `if new_frame:` 里面。相机 30 Hz、控制环 100 Hz，于是一拍里有**两拍**（三分之二）
的指令瞄准点是「测量到的装甲板位置 + 策略残差」——**解析基座整个消失**。

这与另外两条线都不一致：

| 位置 | 每拍行为 | 证据 |
|---|---|---|
| 训练环境 `ChainVecEnv._base_lead` | 跟踪器每拍 coast：`trk_phase += trk_omega * (t - trk_t)` | `gimbal_lab/envs/chain_vec_env.py:972-977` |
| 部署 `PnpActorBridge._lead` | 每拍 coast：`st["phase"] += omega * (now - st["t"])` | `deployment/pnp_bridge.py:179-180` |
| harness（修复前） | 只在**新帧**算，其余拍 `lead = 0` | `simsim_mujoco/sim2sim_eval.py`（修复前 281/288 行） |

策略输出的是「基座之上的残差」，所以基座在三分之二的拍上被抽掉，等于给策略换了一道题。修法是把 coast
抽成纯函数 `_ring_track_lead(track, t, flight, position, radius)`，每拍求值；`track["t"]` 保持在新帧时刻，
不修改跟踪器状态（与 twin 的写法逐项等价，见 `tests/test_mujoco_base_cadence.py` 的 3 项测试）。

## 2 效果拆解（同一命令、同一 6 s / 3 种子协议）

本轮同时暴露了**第二个**缺陷：已提交的那张 §22 表是用 `--base_lead ring`（CLI 默认值）跑的，而交付策略
修的是 `ring_track`。twin 列可以逐位对上：`ring` + `far 0.25` 给 Static 0.480 / 6.95，正是已提交表的
数字；换成 `ring_track` 则是 0.543 / 7.88。两个效应必须分开记账：

| 场景 | 已提交（ring / 旧 harness） | 正确协议（ring_track / 旧 harness） | 正确协议 + 本次修复 |
|---|---|---|---|
| Static | 0.480 / 0.554 | 0.543 / 0.722 | 0.543 / **0.290** |
| Translation | 0.073 / 0.223 | 0.060 / 0.190 | 0.060 / **0.321** |
| 5 rad/s spin | 0.378 / 0.450 | 0.372 / 0.531 | 0.372 / 0.440 |
| 10 rad/s spin | 0.382 / 0.486 | 0.398 / 0.537 | 0.398 / **0.567** |
| 15 rad/s spin | 0.389 / 0.427 | 0.395 / 0.469 | 0.395 / 0.475 |
| 20 rad/s spin | 0.390 / 0.453 | 0.375 / 0.439 | 0.375 / 0.424 |
| Spin + move | 0.144 / 0.469 | 0.150 / 0.318 | 0.150 / **0.395** |
| Spin reversal | 0.377 / 0.394 | 0.389 / 0.420 | 0.389 / 0.415 |
| PnP dropout 10% | 0.387 / 0.420 | 0.403 / 0.439 | 0.403 / 0.371 |
| High latency 120 ms | 0.439 / 0.441 | 0.436 / 0.387 | 0.436 / 0.441 |
| Low bullet speed 18 m/s | 0.333 / 0.343 | 0.345 / 0.390 | 0.345 / 0.388 |
| High inertia（仅 twin） | 0.379 / — | 0.390 / — | 0.390 / — |

（每格 `twin / MuJoCo`；三张表分别是 `_accept6_after.json` 的对照、`_accept_correct_before.json`、
`_accept_correct_after.json`。命令见文末。）

读法：

1. **协议修正把 twin 列整体抬高**（Static 0.480→0.543、10 rad/s 0.382→0.398）：用错基座时，策略在纠正
   一道它没被训练去纠正的题，分数自然低。
2. **本次修复让 MuJoCo 列双向移动**：Translation 0.190→0.321、Spin + move 0.318→0.395、10 rad/s
   0.537→0.567 变好；Static 0.722→0.290 变差。
3. 因此 §22 的结论从「只有 Spin + move 超预算（−0.325）」变成「**三行超预算**：Translation −0.261、
   Spin + move −0.245、10 rad/s −0.170」，而 Static 从 MuJoCo 领先 −0.179 翻成 twin 领先 +0.253。

## 3 Static 掉 0.43 的成因（2026-09-25 当天查清，前面那个假设是错的）

写这一节时的假设是"harness 的跟踪器噪声比 twin 大"。**这个假设被实测推翻**，真因在测量环节：共享的 `VirtualPnPSensor` 只按"在画面内 + 距离 ≤ 12 m"过滤，把四块板全部发出来，而 `run_scenario` 取 confidence 最高的那块；四块板到枪口的距离几乎相同，confidence 由噪声项主导，于是选择近似随机。实测（`scripts/probe_harness_plate_selection.py`）：与"最正面那块"的一致率只有 **51–62%**，**25–39% 的帧**测的是 twin 会判为不可见的板（facing ≤ 0.3，甚至 −1）。静态目标上 coast 项本该≈0，但把"环另一侧、背对相机的那块板"当成测量值，等于让策略对着一块不在视线里的板修正。

修法：把相机模型自己的可见性规则放进共享传感器（`common/measurement_model` 的 `FACING_COS_THRESHOLD` / `MAX_PLATE_RANGE_M`，twin 与机器人侧适配器本来就用这两个常量），修完探针里"不可见帧"降到 **0%**。同协议（6 s、3 种子、5 m、ring_track）MuJoCo Static **0.290 → 0.920**、平均瞄准误差 3.25° → 1.87°；而 5/10/15 rad/s 各行反而降了约 0.06——旧数字里混着"随便瞄哪块板、弹道都会穿过环"的运气成分。详见 `SENSOR_VISIBILITY_20260925.md`。

## 4 复现

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY scripts/sim2sim_acceptance_table.py --checkpoint checkpoints/best_actor.pt --onnx exports/actor.onnx \
    --base_lead ring_track --far_frac 0.25 --mujoco_seconds 6 \
    --out evaluation/reports/sim2sim_acceptance_best_actor.json
$PY -m pytest tests/test_mujoco_base_cadence.py -q
$PY scripts/check_sim2sim_gap.py     # 退出码 1：三行超预算
```

单行快速对照（2 s、5 m、种子 0-2，20 rad/s）：修复前 hit **0.293**、修复后 **0.410**，瞄准误差
3.25°→3.12°。
