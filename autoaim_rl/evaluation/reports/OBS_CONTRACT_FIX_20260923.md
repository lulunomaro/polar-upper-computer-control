# Third harness defect: the `valid` and `confidence` channels meant different things in each engine

Found with `scripts/diag_obs_channels.py`, which runs the same ONNX in both engines on the same scene
and compares the 21-dim actor observation channel by channel (goal §22, follow-up to the fire-logit
finding).

## What the channels said (spin 10 rad/s, base `ring_track`, 300 steps each)

| ch | channel | twin (training contract) | MuJoCo (before) | MuJoCo (after fix) |
|---|---|---|---|---|
| 5 | confidence | 0.222 | **0.562** | 0.146 |
| 6 | target_valid | **0.327** | **0.973** | 0.243 |
| 7 | age | 0.349 | 0.479 | 0.479 |
| 20 | previous fire bit | +0.99 | −0.88 | −0.83 |
| 17 | previous dx | +0.08 | −0.44 | −0.23 |

The twin's `_obs()` defines the contract the actor was trained on:

* `target_valid` = **"a new frame arrived on this control step"**.  The camera runs at 24-45 Hz against
  a 100 Hz control loop, so the twin reports valid ≈ 1/3 of the time even with a perfectly visible
  target, and `confidence = clamp(1 - range/12, 0.05, 0.99)` while fresh, `0` while holding.
* The harness instead fed `target_valid` = *"the held sample is not too old"* (≈ 0.97, i.e. almost
  always true) and the virtual-PnP sensor's own confidence model (mean 0.562 vs the twin's 0.222).

Two of the actor's inputs therefore carried a different meaning in the two engines -- including the
one channel a fire decision keys on most naturally.  That is the mechanism behind "the same weights
give logit +8.8 in the twin and +0.03 in MuJoCo".

## Fix

The harness now reproduces the training contract exactly (`simsim_mujoco/sim2sim_eval.py`): the frame
that just emerged is `target_valid=True` with the range-derived confidence, a held frame is
`target_valid=False` with confidence 0 and a growing age.  The plant, sensor maths and projectile
solver stay independent (goal §20); only the observation *spec* is shared, which §20 explicitly
allows and §3 requires ("deployment and training must reuse the identical implementation").

## Measured effect (same ONNX, same gate, 6 s single-seed rows)

| row | before | after |
|---|---|---|
| s7 MuJoCo static | 13/29 hits, 0.448 | **21/30 hits, 0.700** |
| s7 MuJoCo 10 rad/s | 8/22 hits, 0.364 | **16/31 hits, 0.516** |
| s7 fire logit median (static / 10 rad/s) | +1.60 / +0.03 | **+2.53 / +0.88** |
| s11 MuJoCo static | 25 shots, 0 hits | 1 shot, 0 hits |
| s11 MuJoCo 10 rad/s | 23 shots, 0 hits | 3 shots, 0 hits |

 So the delivered artefact moves visibly toward its twin numbers (twin: 0.591 static / 0.451 at
 10 rad/s), while s11 stays non-transferable -- under the *correct* contract its trigger barely opens
 at all, which is a cleaner statement of its defect than the earlier "fires 25 and misses".

 ## The 3-seed picture (`eval_best_actor.json`, twin 3x128x200 vs MuJoCo 3 seeds x 3 s)
 
 | row | twin | MuJoCo before the fix | MuJoCo after the fix |
 |---|---|---|---|
 | static | 0.591 | 0.511 | **0.593** |
 | 10 rad/s | 0.451 | 0.444 | **0.424** |
 | 20 rad/s | 0.411 | 0.515 | **0.513** |
 
 The static row -- the worst disagreement in every earlier table -- now matches to 0.002, i.e. the
 engines agree as soon as they ask the actor the same question.  10/20 rad/s remain within the row
 noise (spreads 0.06-0.33 at ~10-15 shots per row).

## Reproduce

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY scripts/diag_obs_channels.py --onnx exports/actor.onnx --spin 10        # per-channel table
$PY scripts/diag_fire_logit.py --onnx exports/actor.onnx --base_lead ring_track
$PY scripts/final_verdict.py --checkpoint checkpoints/best_actor.pt --onnx exports/actor.onnx \
    --base_lead ring_track --mujoco_seconds 6
```
