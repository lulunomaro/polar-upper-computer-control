# 基座前导的第三处 train≠eval：MuJoCo harness 在非新帧 tick 上把 `lead` 清零（2026-09-25）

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

## 3 尚未解释的部分（下一件事，不要当成已解决）

Static 掉 0.43 不能归给"修复引入 bug"：静态目标上 ω≈0，coast 项本该几乎为零。剩下的解释是
**harness 的跟踪器噪声比 twin 大**——PnP 噪声让 `omega_meas` 抖动，coast 把它放大成相位漂移（5 m、
0.135 m 靶板，0.32 m 半径下每 1 rad/s 的 ω̂ 误差、33 ms 就对应约 1 cm 的瞄准偏移）。twin 侧同一路径
也在抖，但 twin 的 Δ≡0 参考（0.643）说明它抖得少。要坐实这一点，下一步应把 harness 的
`VirtualPnPSensor` 逐通道噪声与 twin 的 `_sample_measurement` 对齐后再看 Static 行，而不是回头去改前导
的拍子。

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
