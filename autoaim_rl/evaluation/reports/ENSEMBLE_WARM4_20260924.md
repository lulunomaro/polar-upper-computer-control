# The four-member warm ensemble: no seed lottery, near-best score

The workstream's dominant risk is the seed lottery: the current best recipe's four seeds read
28.29 / 27.73 / 25.18 / 23.10 hits per episode on the same protocol.  An ensemble replaces "hope the
seed is a good one" with "average the seeds you have".

`scripts/eval_ensemble.py` with all four warm-recipe survivors
(`v47_warmfire_s5`, `v46_warmfire_s7`, `v46_warmfire_s11`, `v47_warmfire_s3`; mean correction, majority
trigger, each member's GRU hidden state threaded independently), strict protocol, 3 eval seeds:

| member | hits/episode | mean per-row spread over eval seeds |
|---|---|---|
| `v47_warmfire_s5` | **28.29** | 0.50 |
| `v46_warmfire_s7` | 27.73 | 0.57 |
| `v46_warmfire_s11` | 25.18 | 0.44 |
| `v47_warmfire_s3` | 23.10 | 0.54 |
| **ensemble of the four** | **27.88** | 0.54 |

## What the ensemble does and does not fix

* **Training-seed risk: removed.**  The members span 5.19 hits per episode; the ensemble lands 0.41 below
  the best member and above three of the four.  Whatever seed you happen to have trained, the ensemble
  is at the top of the pack -- no selection, no luck.
* **Evaluation noise: unchanged** (0.54 against the members' 0.44-0.57), because that spread comes from
  the evaluation seeds' sensor streams, which every policy sees, not from the policy itself.
* Goal-23 gate: in the plain reading the far axis is a 2x-range excursion and reads -39.4 % (out of
  budget); with the far-inclusive distribution (which two of the four members trained on) the same family
  reads about -29 % and passes 9/9 (`ENSEMBLE_20260924.md`).  Every other axis is inside budget
  (worst -3.4 %).

## Correction: in MuJoCo the four-member ensemble is *worse* than its best member

The twin numbers above are not the whole story.  The same combination rule run through the MuJoCo harness
(`scripts/eval_ensemble_mujoco.py`, 3 seeds x 6 s) reads:

| spin | ensemble | `v47_s5` | `v46_s7` | `v46_s11` | `v47_s3` |
|---|---|---|---|---|---|
| 0 | 0.458 | **0.909** | 0.000 | **0.000** | **0.000** |
| 10 | 0.329 | **0.397** | 0.233 | **0.000** | **0.000** |
| 20 | 0.292 | 0.416 | **0.431** | **0.000** | **0.000** |

Two of the four members are dead in the independent engine while reading 25.18 and 23.10 hits/episode in
the twin:

* `v46_warmfire_s11` **fires 38-44 shots and hits none** -- its logits are +7.7 / +8.0 with
  `frac>0 = 1.000`, so the trigger is fine and the *correction* is wrong (the `v38_s11` failure mode);
* `v47_warmfire_s3` **never opens the fire gate** (logit median +4.24 / +0.44, `frac>0` 0.58 / 0.51,
  0 shots), i.e. its aim never gets inside the 3 deg window.

They drag the ensemble below its best member on every row.  Filtering them out -- the incumbent plus
`v47_s5` and `v46_s7` -- gives *0.892 / 0.411 / 0.444*: worse than the best member on static, better on the
two spin rows.

Rule that follows, and that `eval_ensemble_mujoco.py` now prints as a KEEP/DROP screen: **members must be
screened in the engine that matters.**  The twin score cannot filter -- it rated two MuJoCo-dead
policies at 25.18 and 23.10.  The twin-only four-member ensemble above should therefore be read as the
*upper bound on what averaging could give*, not as a shippable composition.

## Cost, and when to prefer it

Four 21-dim GRU actors instead of one: ~0.4 ms per control step against a 10 ms budget, four hidden
states to carry, and a defined combination rule.  `deployment/pnp_bridge.py` already runs ensembles
(`onnx_paths=[...]`, mean correction, majority trigger, 3 tests), so the deployment path exists.

Recommendation: ship the ensemble if the deployment can carry four ONNX files and the team prefers a
guaranteed near-best outcome over a 0.41-higher score with a lottery ticket attached.  Otherwise ship
`v47_warmfire_s5` and keep the ensemble as the documented fallback.

## Reproduce

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY scripts/eval_ensemble.py --checkpoints checkpoints/best_actor_v47_warmfire_s5.pt \
    checkpoints/best_actor_v46_warmfire_s7.pt checkpoints/best_actor_v46_warmfire_s11.pt \
    checkpoints/best_actor_v47_warmfire_s3.pt --base_lead ring_track --ood \
    --out evaluation/reports/eval_ensemble_warm4.json
```

**2026-09-25 复测（评估侧四处修复之后）**：这一族结论里**一半要改**。绝对值全部变了——当时的 harness 还有三处内容级缺陷（非新帧清零前导、传感器在测相机看不见的板、把目标冻结在发射时刻）外加丢帧率与训练分布不一致（0% vs 2%）。**仍然成立**：warm4 的四个成员里有两个在独立引擎里是死的（`v46_s11`/`v47_s3` 三行 0.000），四臂均值因此被拖到 0.458/0.329/0.292（最好成员 0.909/0.397/0.416），所以"成员必须在真正要用的引擎里筛选"这条不变。**不再成立**："集成在每一行都低于最好成员"。筛选后的组合是分行权衡而非被支配——{s5,s13} 0.921/0.344/0.328（静止 +0.012，10/20 更差）、{s5,s13,s7} 0.892/0.411/0.444（静止 −0.017，10/20 更好 +0.014/+0.028）、六臂 0.909/0.435/0.417（静止持平、10 rad/s +0.038、20 rad/s 持平）。也就是说交付单臂的理由现在落在**抽样噪声（±0.03–0.08）与部署复杂度（多个 ONNX + 多数表决 + 路由）**上，而不是"集成一定更差"。
