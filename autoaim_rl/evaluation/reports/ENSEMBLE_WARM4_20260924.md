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
