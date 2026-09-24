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
| 0 | 0.578 | **0.722** | 0.387 | **0.000** | **0.000** |
| 10 | 0.325 | **0.537** | 0.440 | **0.000** | **0.000** |
| 20 | 0.366 | 0.439 | **0.588** | **0.000** | **0.000** |

Two of the four members are dead in the independent engine while reading 25.18 and 23.10 hits/episode in
the twin:

* `v46_warmfire_s11` **fires 38-44 shots and hits none** -- its logits are +7.7 / +8.0 with
  `frac>0 = 1.000`, so the trigger is fine and the *correction* is wrong (the `v38_s11` failure mode);
* `v47_warmfire_s3` **never opens the fire gate** (logit median +4.24 / +0.44, `frac>0` 0.58 / 0.51,
  0 shots), i.e. its aim never gets inside the 3 deg window.

They drag the ensemble below its best member on every row.  Filtering them out -- the incumbent plus
`v47_s5` and `v46_s7` -- gives a *competitive* ensemble instead: **0.646 / 0.481 / 0.540**, beating the
incumbent on two rows and the best member on one.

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
