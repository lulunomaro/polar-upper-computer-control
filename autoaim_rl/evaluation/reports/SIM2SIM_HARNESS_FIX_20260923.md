# The MuJoCo harness fed the actor a different observation on dropped frames (fixed 2026-09-23)

## What was wrong

`simsim_mujoco/sim2sim_eval.py` built the actor observation like this:

```python
best = max(dets, key=lambda d: d.confidence, default=None)
pnp  = best or PnPObservation(timestamp=t - builder.max_measurement_age_s,
                              target_valid=False, ..., x=0.0, y=0.0, z=0.0, ...)
obs  = builder.build(..., age_s=sensor.latency_s)
```

`dets` is *replaced* by whatever the sensor emits on a camera tick, so on any tick where the frame
was dropped (or the plate left the field of view) it was empty and the actor received
**position `(0,0,0)` with `target_valid = 0`** and a **constant** `age`.  The training environment
does the opposite: it *holds* the last measurement, flags it invalid, and lets `meas_age` grow.  So
the harness asked a different question on exactly the ticks the "PnP dropout" row is about -- and on
9.6 % of ticks in *every* row, because the numpy sensor's `dropout_p = 0.02` draws 1-5 frame bursts
(measured: 9.6 % of frames dropped at the 2 % setting, 31 % at 10 %).

## Fix

Hold the last emitted `PnPObservation` (twin semantics), report its true age
`t - sample.timestamp` clipped to the same 0.12 s ceiling the environment uses, keep the trigger
requiring a *fresh* frame, and let the aim path run on the held measurement exactly as the
environment does.  The MuJoCo engine keeps its own plant, sensor maths and projectile solver
(goal §20) -- only the observation contract is shared, which §20 explicitly allows.

## Measured effect (`scripts/diag_dropout_row.py`, delivered `best_actor.pt`, spin 10 rad/s, 6 s)

| 引擎/策略 | dropout | shots | hits | hit_rate | 丢帧比例 |
|---|---|---|---|---|---|
| twin (policy) | 2 % | 11.45 | 5.18 | 0.451 | - |
| twin (policy) | 10 % | 9.82 | 4.42 | 0.439 | - |
| MuJoCo policy, **old harness** | 2 % | 34 | 9 | **0.265** | 0.096 |
| MuJoCo policy, **old harness** | 10 % | 27 | 2 | **0.074** | 0.310 |
| MuJoCo policy, fixed harness | 2 % | 19 | 11 | **0.579** | 0.096 |
| MuJoCo policy, fixed harness | 10 % | 22 | 2 | **0.091** | 0.310 |
| MuJoCo Δ≡0 (baseline), old | 10 % | 39 | 14 | 0.359 | 0.310 |
| MuJoCo Δ≡0 (baseline), fixed | 10 % | 34 | 15 | **0.441** | 0.310 |

 Two conclusions:

 1. **The old "PnP dropout +0.389 engine gap" was mostly a harness defect.**  With the hold in place
    the baseline row moves 0.359 -> 0.441 and the plain 2 % row moves 0.265 -> 0.579, i.e. the harness
    had been under-commanding on every dropped tick in every row of the §22 table.  The published
    12-row table now reads **twin 0.445 / MuJoCo 0.239 (+0.206)** for that row (`FINAL_VERDICT.md`
    §4), against `+0.389` before -- and with a **3-seed spread of 0.583**, i.e. the row swings from
    "never hits" to "0.58" depending on the sensor stream.  A row that unstable is evidence about the
    policy, not about the engine.
 2. **A real defect remains, and it is isolated to the learned correction.**  Same run, same trigger,
    correction forced to zero (`ZeroDeltaOnnxPolicy`): **0.409**; with the learned correction:
    **0.091**.  The trigger is fine (same 21-22 shots); the correction is what breaks at 10 % frame
    loss.  The twin does not show it (0.451 -> 0.439), which is itself informative: the twin's frame
    loss and the harness's are not the same event stream.

## Why the correction breaks there (and the fix that follows)

The twin trains with a **fixed** 2 % dropout rate (`ChainVecCfg.dropout_p`, scaled by `dr_scale`),
while goal §12/§13 configure a **0-10 %** band and the acceptance table tests 10 %.  The correction
was therefore never trained in the regime the row measures.  That gap is now closed in code:

* `ChainVecCfg.dropout_p_max` + `--dropout_p_max`: every environment draws its own dropout rate from
  `[dropout_p, dropout_p_max]` at reset (scaled by `dr_scale` like the other axes; DR0 still means no
  dropout).  Default 0 keeps the previous behaviour *and* the previous RNG stream, so every existing
  checkpoint reproduces byte-identically.
* `tests/test_phase12_dropout_dr.py` (4 tests): default keeps 2 %, the band is per-env inside
  [0.02, 0.10], DR0 switches dropout off, and a wider band loses measurably more frames.
* Training arm `scripts/_run_v42_queue.ps1` (waits for the v40 marker): the delivered v38 recipe plus
  `--dropout_p_max 0.10`, two seeds.

## Second measurement defect fixed in the same pass

 Every MuJoCo row used to be **one** 3-6 s run (20-50 shots), so a row carried roughly ±0.15 of shot
 noise -- bigger than most of the gaps the table is used to argue about.  `sim2sim_acceptance_table.py`
 and the MuJoCo block of `eval_checkpoint.py` now average **three seeds** and record `mujoco_spread`
 next to the mean in the JSON (measured spreads: 0.05-0.17 on most rows, 0.583 on the dropout row).

 A second source of unreproducibility was found in the same pass: onnxruntime ran the actor
 multi-threaded and the reduction order decided marginal fire decisions, so the same row with the same
 seed read 0.091 in one process and 0.000 in another.  `OnnxPolicy` now builds a single-threaded
 session and two independent processes agree digit for digit (verified on three rows).

## Reproduce

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY scripts/diag_dropout_row.py --checkpoint checkpoints/best_actor.pt --onnx exports/actor.onnx \
    --base_lead ring_track                     # per-engine counters, dropout 2 % vs 10 %
$PY scripts/sim2sim_acceptance_table.py --checkpoint checkpoints/best_actor.pt \
    --onnx exports/actor.onnx --base_lead ring_track --mujoco_seconds 6 --mujoco_seeds 0 1 2 \
    --out evaluation/reports/sim2sim_acceptance_best_actor.md
$PY -m unittest tests.test_phase12_dropout_dr -v
```
