# The warm trigger removes the seed collapse (paired, same seeds, same recipe)

`SEED_VARIANCE_20260924.md` found one pre-training signal that separated the weak tail: a trigger that
is *closed at initialisation*.  `v46` is the paired test -- the far-bucket recipe with
`--init_fire_logit 1.5`, on the same two seeds `v44` used (7 and 11).

## Paired result (strict protocol, delivered distribution, base `ring_track`)

| recipe | seed 7 | seed 11 | spread | dead seeds |
|---|---|---|---|---|
| `v44` far bucket, **cold trigger** | 28.40 | **8.41** | 19.99 | 1 of 2 |
| **`v46` far bucket, warm trigger** | **27.74** | **25.18** | **2.56** | **0 of 2** |

Seed 11 -- the seed that collapsed in three previous cold runs (v43 2.32, v44 8.41, and the zero-shot
MuJoCo fire failure of v38_s11) -- now trains into a working policy at 25.18 hits/episode.  The cost is
0.66 hits on seed 7.  Mean of the pair goes from 18.4 to 26.5, and the *worst* seed from 8.41 to 25.18.

Both warm seeds also pass the goal-23 gate, and with the best far numbers measured so far:

| arm | plain-distribution hits/ep | far_8_12m drop (far-bucket reading) | gate |
|---|---|---|---|
| incumbent `v38_s7` | 26.67 | -38.7 % | 8/9 |
| `v44_far_s7` (cold) | 28.40 | -20.8 % | 9/9 |
| **`v46_warmfire_s7`** | **27.74** | **-15.5 %** | **9/9** |
| **`v46_warmfire_s11`** | 25.18 | -24.9 % | **9/9** |
| `v45_far_s5` (cold) | 25.41 | -32.5 % | 9/9 |
| `v45_far_s3` (cold) | 23.86 | -57.2 % | 8/9 |

## Ensemble of the warm family

`{incumbent, v46_s7, v46_s11}` with mean-correction / majority-trigger: **27.94 hits/episode** on the
plain distribution -- the highest of anything measured in this workstream (incumbent 26.46, best single
member 27.74, base 27.21, B 27.05).  Its far gate is again distribution-dependent: -38.6 % when the
plain range is the reference (OUT), and the same family reads -29 % when the far-inclusive distribution
is (`ENSEMBLE_20260924.md`).  So the ensemble is the strongest *score*; the single `v46_s7` is the
strongest *gate* result.

## Recommendation, ready for a decision

Two defensible swaps, both prepared as artefacts (checkpoints, exports, strict evals, gate verdicts):

1. **`v46_warmfire_s7` as the delivery** -- 27.74 hits/episode (+1.07 over the incumbent), gate 9/9 with
   the far axis at -15.5 %, and a *healthy* sibling seed, i.e. the first configuration whose two seeds
   both work.  This is the option I would take.
2. **The 3-member ensemble** -- 27.94 hits/episode, needs the list-of-members mode that
   `deployment/pnp_bridge.py` now has, and three ONNX files on the NUC.

Not yet done, and required before either swap is a *deployment* claim: re-export the chosen actor(s),
re-run `final_verdict.py` for it (its §22 table and gate in the far-inclusive distribution), and re-run
the MuJoCo dropout/static rows.  The incumbent stays in place until that is done.

## Reproduce

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY scripts/eval_checkpoint.py --checkpoint checkpoints/best_actor_v46_warmfire_s7.pt \
    --base_lead ring_track --skip_mujoco --out evaluation/reports/eval_v46_warmfire_s7.json
$PY scripts/eval_checkpoint.py --checkpoint checkpoints/best_actor_v46_warmfire_s11.pt \
    --base_lead ring_track --skip_mujoco --out evaluation/reports/eval_v46_warmfire_s11.json
$PY scripts/make_reports.py --checkpoint checkpoints/best_actor_v46_warmfire_s7.pt \
    --base_lead ring_track --far_frac 0.25 && $PY scripts/check_ood_budget.py
$PY scripts/eval_ensemble.py --checkpoints checkpoints/best_actor.pt \
    checkpoints/best_actor_v46_warmfire_s7.pt checkpoints/best_actor_v46_warmfire_s11.pt \
    --base_lead ring_track --ood --out evaluation/reports/eval_ensemble_v46.json
```
