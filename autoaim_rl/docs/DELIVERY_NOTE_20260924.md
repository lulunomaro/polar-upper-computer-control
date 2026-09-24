# 交付说明（2026-09-24）：`v47_warmfire_s5` 已上任

上一版（`docs/DELIVERY_NOTE_20260923.md`，`v38_s7`）**已被替换**，原因见下面的对照。旧的检查点与 ONNX
完整保留，回滚路径在最后一节。

## 身份（可核对）

| 角色 | 文件 | SHA-256（前 16 位） |
|---|---|---|
| 交付权重 | `checkpoints/best_actor.pt` = `best_actor_v47_warmfire_s5.pt` | `46c85dbc2a3a1c0d` |
| 交付 ONNX | `exports/actor.onnx` = `actor_v47_warmfire_s5.onnx`（+ `actor.json`） | `5ee2a3ac74de91a6` |
| 前任（回滚用） | `best_actor_incumbent_v38_s7.pt` / `actor_incumbent_v38_s7.onnx` | - |

配方：`ring_track` 解析基座 + 零初始化动作头 + std 0.05/0.10 + `jerk_penalty 1.0` +
**`--far_frac 0.25`**（8–12 m 距离桶）+ **`--init_fire_logit 1.5`**（触发器从第一步就打开）。

## 为什么换

| 检查 | 前任 `v38_s7` | **现任 `v47_warmfire_s5`** |
|---|---|---|
| twin 命中/回合（原分布 3×128×200） | 26.67（动作头 −0.54） | **28.29（+1.06）** |
| §23 门（9 轴） | 8/9，远距 **−38.7 %** | **9/9，远距 −19.9 %** |
| MuJoCo 0.722 / 0.537 / 0.439（静止/10/20 rad/s） | 0.620 / 0.482 / 0.464 | **0.722 / 0.537 / 0.439** |
| MuJoCo 开火 logit 中位 / `frac>0` | +0.03 / **0.50**（抛硬币） | +5.27 / **0.83** |
| 兄弟种子 | MuJoCo 里 0 发（死） | 25.18 / 27.74 / 23.16（都活） |

决定性的一条来自 MuJoCo 候选筛查（`evaluation/reports/MUJOCO_SCREEN_20260924.md`）：六个 twin 成绩最好的臂里
**三个在独立引擎里不可用**，而 `v47_warmfire_s5` 是**唯一在两个引擎里都顶尖**的——twin 最高分、MuJoCo 静止与
10 rad/s 两行最好。

## 验收证据（都在 `evaluation/reports/`）

| 文件 | 内容 |
|---|---|
| `FINAL_VERDICT.md` | 交付件的完整验收包（§19 对照 + oracle + §23 门 + §22 十二行表） |
| `eval_best_actor.json` | 严格口径逐场景（twin）+ MuJoCo 3 种子行 |
| `mujoco_candidate_screen.json` | 六个候选在 MuJoCo 的 KEEP/DROP 筛查 |
| `robustness_report*.{md,json}` + `ood_curves*.json` | §23 预算门与退化曲线 |
| `real_conditions_v47_s5.json` | 按实车日志条件（延迟/有效帧率/失明段/假目标/带宽）压测 |
| `real_trace_replay.json` | 35k 步实车流回放（帧约定待上游确认，见 `REAL_TRACE_REPLAY_20260924.md`） |

## 已知限制（不得当成已解决）

1. **静止行**：twin 里 9.70 对自身 Δ≡0 的 10.45（MuJoCo 里反而是优势：0.722 对基座 0.652）。四条训练侧
   杠杆（`--static_frac` v39/v50、定价 1.0/10.0 v51/v52）全部实测无效或看种子，见 `STATIC_GATE_20260924.md`。
2. **10 % 丢帧行**：MuJoCo 里修正量为 −0.025，但三种子极差 0.583，单行结论不可靠。
3. **平移**：交付配方不覆盖平移；最好的平移臂（v36/v49 家族）四个种子里只有两个可用（10.08/10.19 对
   3.27/4.95），要用需单独选种子并按运动状态切换策略。
4. **真机未验证**：§27 shadow / §28 空放 / §29 实弹 / §30 实车日志回灌 DR 都还没有实机数据；
   回放工具已就绪（`scripts/replay_real_trace.py`），但需要上游把量测流的坐标系写清楚。
5. **种子彩票仍在**：这套训练不同种子差别很大（本次交付的四个兄弟 28.29/27.74/25.18/23.16）；
   训练脚本现在默认带 `--health_check`，`--abort_on_collapse` 可让队列丢掉死种子。
   2026-09-24 又补测两个种子（13、17，`evaluation/reports/SEED_SCREEN.md`）：s13 通过（twin 25.74、
   门 9/9、MuJoCo 0.736/0.434/0.423，MuJoCo 静止行是迄今最好的），s17 被淘汰（twin 21.30、远距门
   −42.9% 不达标、MuJoCo 0.12/0.14/0.10）。六个种子合计 **28.29 / 27.74 / 25.74 / 25.18 / 23.16 /
   21.30**，4/6 过 §23 门——交付件仍是其中 twin 最高、MuJoCo 10/20 rad/s 最好的一只，
   单个新种子都没有同时在两个引擎上超过它。

## 回滚

```bash
cd D:/claude2/fangzhen/refs/polar-upper-computer-control/autoaim_rl
cp checkpoints/best_actor_incumbent_v38_s7.pt checkpoints/best_actor.pt
cp exports/actor_incumbent_v38_s7.onnx      exports/actor.onnx
cp exports/actor_incumbent_v38_s7.json      exports/actor.json
```

## 复现

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY scripts/final_verdict.py --checkpoint checkpoints/best_actor.pt --onnx exports/actor.onnx \
    --base_lead ring_track --far_frac 0.25 --mujoco_seconds 6
$PY scripts/eval_real_conditions.py --checkpoint checkpoints/best_actor.pt --base_lead ring_track \
    --out evaluation/reports/real_conditions_v47_s5.json
$PY -m unittest discover -s tests          # 196 项
```
