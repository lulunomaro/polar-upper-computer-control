# The real spurious-target model, and the policy under it

`origin/main`'s 2026-09-22 run analysis (`analysis/sim/s3_final_report.md`, 11 segments / 915.7 s /
21013 adjacent differences) measures what the real pipeline's *false directions* look like.  This is the
second real-data axis after the near/fast timing study (`REAL_CONDITIONS_20260924.md`).

## What the real logs measure

| quantity | real value |
|---|---|
| raw direction jumps | >15 deg: 272, >30 deg: 58, >90 deg: 6 |
| episodes after merging within 0.2 s | **172** |
| rate | **11.27 / min** while operating (49.1 / min conditional on being locked) |
| coupled to a lock loss within 1 s | **82 %** |
| amplitude | median **22.6 deg**, p90 44.7, p99 **170.1** |
| duration | median **130 ms**, p90 438 ms |
| what gets through | the bridge's filters (68.8 deg / 0.25 s glitch, 45.8 deg / 0.40 s reacq) pass **30-69 deg** false directions into normal tracking |
| reacquisition gap | lognormal, median ~0.47 s |

## What the twin modelled before this

The `--dr_extra` outlier axis applied, with p = 2 %, a **single frame rotated by a fixed 30 deg**.  So the
rate was roughly right (11.27/min x 130 ms is a ~2.4 % duty cycle) but the *shape* was wrong in the two
ways that matter: **no >90 deg tail** (real: 3.5 % of episodes) and **one frame instead of 130-438 ms**
(4-13 frames at 30 Hz).

## The measured model, now in the twin (off by default)

`ChainVecCfg` gains `spurious_rate_per_s`, `spurious_amp_median_deg`, `spurious_amp_sigma_deg`,
`spurious_tail_p`, `spurious_dur_median_s`, `spurious_dur_sigma`: Poisson arrivals, lognormal amplitude
with a 3.5 % uniform tail above 90 deg, lognormal duration, and the reported direction rotated about the
vertical (the same perturbation shape the existing outlier uses).  Three tests pin the duty cycle
(~2-3 %), the amplitude median, and the presence of the tail.

## The policy under it (candidate `v47_warmfire_s5`, 3 seeds)

| scenario | spin 0 | spin 10 |
|---|---|---|
| twin nominal: 9.70 hits/ep, 0.681 hit rate | - | 5.17, 0.438 |
| **measured false targets (11.27/min)** | 9.02, 0.650 | 4.61, 0.412 |
| **3x the measured rate** | 8.12, 0.619 | 4.21, 0.397 |
| incumbent, measured rate | 7.68, 0.556 | 4.65, 0.429 |
| incumbent, 3x | 7.09, 0.539 | 4.39, 0.423 |

* The measured false-target model costs the candidate **7 % (static) / 11 % (10 rad/s)** of its hits per
  episode; tripling the rate costs 16 % / 19 %.  No collapse, and the reacquisition time stays 28-39 ms.
* The candidate is **ahead of the incumbent on the static row** (9.02 vs 7.68; at 3x, 8.12 vs 7.09) and
  level at 10 rad/s.

## The other real-log findings that touch this design

* **Frame-IMU sync is not a threat** (`analysis/sim/s5_sync_report.md`): residual sync error at 5 ms is
  RMS 0.33 deg / max 1.6 deg, and the observed p99 17.4 deg inter-frame jumps cannot come from it.  Our
  observation contract does not model IMU-vs-frame sync, and this says it does not need to.
* **Real yaw rates** (`s5`, 8520 frames): median 0.565, p90 2.04, p99 2.66, max 2.78 rad/s -- inside the
  twin's `rate_max` DR range (1.6-3.0 rad/s).
* **The real bridge's reacquisition is slower than the policy's**: `reacq_jump / reacq_confirm` gives a
  critical 2.0 rad/s, and a target above it waits `~3.91/omega` s (2.5/3/4 rad/s -> 1.57/1.30/0.98 s)
  before acceptance (`analysis/sim/s4_reacq_report.md`).  Our policy reacquires in 28-39 ms of simulated
  time, so on the real machine the *bridge state machine*, not the policy, will set the reacquisition
  budget.
* **A safety finding in the real stack, worth passing on**: that same report shows `hold_loss` and
  `hold_glitch` returning `fire=2` with `tracking=true`, i.e. the bridge can keep firing while it is
  holding through a loss or a glitch.  Our own safety wrapper refuses fire whenever the frame is stale
  (`deployment/safety.py`); the real bridge's gate is the one that needs the fix.

## Reproduce

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY scripts/eval_real_conditions.py --checkpoint checkpoints/best_actor_v47_warmfire_s5.pt \
    --base_lead ring_track --out evaluation/reports/real_conditions_v47_s5.json
git show origin/main:analysis/sim/s3_final_report.md | head -n 60
```
