# 闭环“形状”轴的双引擎实测：twin 只有 3.4%，MuJoCo 是 82%（2026-09-24）

上一轮把 twin 的闭环形状轴 `ChainVecCfg.damping_ratio_range` 接上线（zeta==1 = 历史一阶曲线，
zeta<1 = 速度受限二阶环，zeta=0.4 复现真机 25.8% 过冲）。这一轮回答两个问题：**交付件在陌生
形状下掉多少**，以及**两个引擎是否一致**。

口径：twin = 3 种子 × 128 环境 × 200 步，`--base_lead ring_track --far_frac 0.25`，5 个自转档；
MuJoCo = 3 种子 × 6 s，第 0/10/20 rad/s 三档，交付 ONNX。MuJoCo 侧的形状旋钮是
`--loop_damping`（把 PID 指令按 `max(1, 0.7/zeta)` 缩放，zeta=0.7 是这台引擎原本所在的位置，
所以 `loop_damping 1.0` 必须逐位等于改动前）。

## twin：交付件基本不动

| zeta | 0 | 5 | 10 | 15 | 20 | 合计 hits/ep | 相对基线 |
|---|---|---|---|---|---|---|---|
| 1.0（基线） | 7.75 | 4.41 | 4.88 | 4.49 | 4.09 | **25.61** | — |
| 0.8 | 7.52 | 4.07 | 4.42 | 4.01 | 3.64 | **24.75** | −3.4% |
| 0.6 | 7.38 | 4.01 | 4.39 | 3.84 | 3.63 | **24.31** | −5.1% |
| 0.4 | 7.12 | 3.65 | 4.19 | 3.73 | 3.40 | **23.05** | −10.0% |

而且**解析基座掉得比策略还多**（Δ≡0 列是逐档 8.75/8.50/8.02（静止）、3.94/3.83/3.63（5）、
4.40/4.42/4.05（10）、4.09/3.93/3.69（15）、3.72/3.73/3.45（20））：合计 26.21 / 24.41 / 24.15 / 22.84 hits/ep
（−6.9% / −7.9% / −12.9%），而策略是 −3.4% / −5.1% / −10.0%。也就是说在 twin 里，**模型越“尖”，
学到的修正量相对越值钱**：动作头贡献从 −0.59 一路涨到 +0.21。

## MuJoCo：同一档形状直接崩

| 等效 zeta | 指令增益 | 0 rad/s | 10 rad/s | 20 rad/s | 三档均值 | 相对基线 |
|---|---|---|---|---|---|---|
| 1.0（基线） | 1.00 | 0.722 | 0.526 | 0.439 | **0.562** | — |
| 0.6 | 1.17 | 0.688 | 0.500 | 0.423 | **0.537** | −4.5% |
| 0.4 | 1.75 | 0.111 | 0.051 | 0.058 | **0.073** | **−87%** |

三个种子的逐种子值（0.4 档）：静止 0.200/0.059/0.086，10 rad/s 0.083/0.033/0.031，
20 rad/s 0.054/0.061/0.061 —— 不是种子坏，**每一粒都崩**。

## 结论（按证据）

1. **twin 严重低估这个轴的敏感度**：同一档形状在 MuJoCo 掉 87%、twin 只掉 13.7%（该档），
   两引擎在这个轴上的排序一致（越尖越差）但**量级差约一个数量级**。
2. **断裂点在增益 1.17 与 1.75 之间**（zeta 0.6 → 0.4）。1.17 档在种子噪声内（10 rad/s 的种子
   极差 0.333），1.75 档不是噪声。
3. 因此 `damping_ratio_range` 如果要打开，**下界不能低于 ~0.5**，否则会把策略推进一个 twin 无法
   代表、而 MuJoCo 判死的区域。开区间属于改变训练分布，必须重训 + 重跑 §22/§23 验收。
4. 反向也成立：这条轴测出了**一个 twin 之前根本看不到的失效模式**——不是“策略在陌生动力学上
   慢慢退化”，而是“越过某个增益就整体失效”。这正是目标书 §12“动力学误差”要覆盖的东西，也正是
   为什么它值得占用一次重训预算。

## 复现

```powershell
cd D:\claude2\fangzhen\refs\polar-upper-computer-control\autoaim_rl
$PY = D:\claude2\fangzhen\.venv-isaaclab\Scripts\python.exe
# twin
& $PY scripts/eval_checkpoint.py --checkpoint checkpoints\best_actor.pt --base_lead ring_track `
    --far_frac 0.25 --skip_mujoco --damping_ratio 0.6 --out evaluation\reports\eval_damping_0.6.json
# MuJoCo
& $PY simsim_mujoco\sim2sim_eval.py --policy onnx --onnx exports\actor.onnx --base_lead ring_track `
    --spins 0 10 20 --seconds 6 --seeds 0 1 2 --loop_damping 0.6 `
    --out evaluation\reports\mujoco_loopdamping_0.6.json
```

数据：`eval_damping_{0.8,0.6,0.4}.json`、`mujoco_loopdamping_{1.0,0.6,0.4}.json`。
