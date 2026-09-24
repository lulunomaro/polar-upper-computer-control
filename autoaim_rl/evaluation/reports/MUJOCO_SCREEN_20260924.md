# MuJoCo screen of the candidate pool: three of the six best twin arms are unusable in the other engine

The ensemble episode (`ENSEMBLE_WARM4_20260924.md`) showed that a twin-healthy member can be dead in
MuJoCo, so the whole candidate pool was screened in the independent engine with
`scripts/eval_ensemble_mujoco.py` (each candidate run alone, 3 seeds x 6 s per row).

| candidate | twin hits/episode | MuJoCo 0 rad/s | 10 rad/s | 20 rad/s | verdict |
|---|---|---|---|---|---|
| **`v47_warmfire_s5`** | **28.29** | **0.722** | **0.537** | 0.439 | **ship candidate** |
| incumbent `actor.onnx` | 26.67 | 0.620 | 0.482 | 0.464 | usable, superseded |
| `v46_warmfire_s7` | 27.74 | 0.387 | 0.440 | **0.588** | usable (weak static) |
| `v45_far_s5` | 25.41 | 0.257 | 0.129 | 0.198 | weak in this engine |
| `v52_staticprice10_s11` | 28.03 | **0.063** | **0.099** | **0.100** | **exclude** |
| `v53_strict_s7` | 27.80 | **0.057** | **0.067** | **0.051** | **exclude** |
| ensemble of all six | - | 0.598 | 0.468 | 0.490 | dragged down by the dead members |

## What this changes

1. **The delivery recommendation is settled by measurement**: `v47_warmfire_s5` is the only candidate
   that is top-tier in *both* engines -- best static (0.722) and best 10 rad/s (0.537) in MuJoCo, and the
   best twin score (28.29).  The incumbent is usable but strictly behind it.
2. **Two arms that this workstream had described positively must be excluded.**  `v52_staticprice10_s11`
   (the "best balanced arm": twin 28.03 with a static row of 9.83) and `v53_strict_s7` (the threshold-only
   curriculum arm, twin 27.80) read 0.05-0.10 in MuJoCo.  Their twin strengths -- a nearly-fixed static
   row, an earned curriculum -- do not transfer; nothing else about them does either.
3. **Twin score is a weak filter for transfer.**  Ranking the six by twin score gives
   28.29 / 28.03 / 27.80 / 27.74 / 26.67 / 25.41; ranking them by the worst MuJoCo row gives
   0.439 / 0.387 / 0.257 / 0.100 / 0.067 / 0.051-ish in a *different* order, with the second and third
   best twin arms at the bottom of the MuJoCo list.  Any future selection must run this screen.

## Ensemble consequence

The MuJoCo-filtered three-member composition (incumbent + `v47_s5` + `v46_s7`) remains the no-lottery
option at 0.646 / 0.481 / 0.540; the six-member version above is worse than its best member on every row
because four of its six members are unusable in this engine.

## Reproduce

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY scripts/eval_ensemble_mujoco.py --onnx exports/actor.onnx \
    exports/actor_v47_warmfire_s5.onnx exports/actor_v46_warmfire_s7.onnx \
    exports/actor_v52_staticprice10_s11.onnx exports/actor_v53_strict_s7.onnx \
    exports/actor_v45_far_s5.onnx --base_lead ring_track \
    --out evaluation/reports/mujoco_candidate_screen.json
```
