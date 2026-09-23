# 交付说明（2026-09-23）

## 交付的检查点：`best_actor_v38_track_s7.pt`（= `checkpoints/best_actor.pt`）

配方：

```
base_lead      = ring_track        # 带滑行 + ω 平滑的环跟踪器（与 baseline B 同级：Δ≡0 参考 27.23）
aim head 初值   = 零初始化（= 基座本身）
exploration std = 0.05（上限 0.10）
jerk_penalty   = 1.0（修正量逐帧变化的价格）
课程            = configs/curriculum.yaml，按成功率升级（阈值 ×0.65、cap 60）
```

为什么是 s7 而不是 twin 数字更好的 s11：

| 候选 | twin 命中/回合 | OOD 门（9 轴） | **MuJoCo 学习开火** | 结论 |
|---|---|---|---|---|
| v38_s11 | **27.11** | 9/9 达标 | **0.000（fired 25 发、0 命中，修正量不迁移）** | 不能作为交付 |
| **v38_s7** | 26.67 | 8/9（远距 −39%，超预算 4 点） | **0.511 / 0.444 / 0.515**（静止/10/20 rad/s，修好 harness 后的 **3 种子均值**；逐行 spread 见 JSON） | **交付** |

目标书明确写"最终目标不是 Isaac Lab 命中率最高，而是 **Isaac ≈ MuJoCo ≈ 真机**"，所以交付按
**迁移能力**选：s7 在 MuJoCo 里能开火并能命中（29 发 13 中 / 22 发 8 中），s11 虽然 twin 更高、
OOD 门更全绿，但在 MuJoCo 里 **25 发 0 中**（修正量/瞄准通道不迁移）。

> 更正（2026-09-23 夜，两次）：之前这里写的是"s11 一发不出"。逐帧记录 logit 后先是发现它**开了
> 23-25 发、全部脱靶**（"0.000"是 *hit_rate* 不是发数）；随后又发现 harness 的 `valid`/`confidence`
> 两个通道与训练契约不同义（详见 `evaluation/reports/OBS_CONTRACT_FIX_20260923.md`），修好后 s11
> 变成**只开 1-3 发**（正确契约下触发器几乎不开），而交付件 s7 的 MuJoCo 行明显变好
> （静态 13/29 → **21/30**，10 rad/s 8/22 → **16/31**）。同一份权重在 twin 里 logit 中位数 +8.8、
> 修好前的 harness 里 +0.03 —— "种子依赖"的真相是**观测契约不一致**，已修。

## 交付物清单

| 文件 | 内容 |
|---|---|
| `checkpoints/best_actor.pt` | 交付权重（= v38_s7） |
| `exports/actor.onnx` + `actor.json` | 只含 Actor 的 ONNX（hidden in/out，`critic_included: false`，ONNX↔torch ≤1.2e-7） |
| `deployment/onnx_runtime.py` | 部署运行时示例（相机 60 Hz / RL 100 Hz / PID 1000 Hz；无新帧时 age 增长、GRU 保持） |
| `evaluation/reports/FINAL_VERDICT.md` | §19 对照 + oracle + §23 门 + §22 12 行表 |
| `evaluation/reports/sim2sim_acceptance_best_actor.md/.json` | §22 十二行逐场景 twin vs MuJoCo（**3 种子均值**，6 s/行） |
| `evaluation/reports/SIM2SIM_HARNESS_FIX_20260923.md` | 修掉的 harness 丢帧口径缺陷（含修复前后逐引擎计数） |
| `evaluation/reports/DR_COST_20260923.md` | 全 DR 代价与 `--dr_extra` 口径 |
| `evaluation/reports/robustness_report.md` + `check_ood_budget.py` | §23 OOD 曲线与 35% 预算门 |
| `evaluation/reports/axis_response_compare.json` | §21 轴响应差（twin 0 超调 vs MuJoCo 真实 PID 25.8%） |
| `docs/PHASE1_2_REPORT.md` | 完整实验史（含全部负结果与三处口径修正） |
| `docs/GOAL_CONFORMANCE.md` | 目标书 §1–§39 逐条证据索引 |

## 已知限制（不得当作已解决）

1. **真机那一环没有任何数据**（§27 shadow / §28 无弹测试 / §29 低射频 / §30 实车日志校准）；
2. **开火通道的迁移有种子依赖**（v38_s11 在 MuJoCo 0 发）——交付件是能迁移的那一颗种子，但这个
   脆弱性本身没有解决；
3. **远距 8–12 m 超出 35% 预算 4 个点**（v38_s7 的 OOD 曲线），v38_s11 全绿但不可交付；
4. §12 的质量/阻尼/回齿/枪口偏移四条轴取值是**工程假设**，需台架数据标定；
5. MuJoCo 的 Translation / Spin+move 两行仍差（v36 的平移课程在队列里验证）；
6. **10% 丢帧（已澄清）**：旧测到的"动作头崩"（0.091）是**观测契约缺陷**造成的——修好后同一份交付件
   在 10% 丢帧下是 **0.375**（修正量强制 0 为 0.400、Δ≡0 基线 0.441），与 twin 0.439 同档。
   专门为它补训的 v42（`--dropout_p_max 0.10`）反而**得不偿失**：干净分布 24.55 命中/回合（交付件
   26.67），动作头 −2.66，所以**不采纳**；§24 的 stale-hold 回退也已实测（0.375 / 0.15 s→0.304 /
   0.20 s→0.417），暂不启用（30 Hz 相机下 0.15 s 会在正常运行时触发）。见 `V42_DROPBAND_20260924.md`。
7. **MuJoCo 单行样本小**（6 s/行 ≈12-25 发，3 种子均值）：多数行 spread 0.05–0.17，**PnP dropout 行
   spread 高达 0.583**（有的 seed 一发不中、有的 0.58）——**行间差小于 ~0.15 不要当结论**，必须看
   `sim2sim_acceptance_best_actor.json` 里的 `mujoco_spread`；twin 侧同一 seed 也会因 CPU 线程数抖动 ~±0.05。
