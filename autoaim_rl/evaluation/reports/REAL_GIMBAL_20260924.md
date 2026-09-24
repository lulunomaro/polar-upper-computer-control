# The real yaw loop, identified from the live logs -- and what our DR assumed

Third real-data axis from `origin/main` (`analysis/agent_D_control.md`, 11 live files, ~21.8k samples at
100 Hz, only `aim_mode=1 & out_active=1 & ctrl>0.5`).

## What was measured

| quantity | real value |
|---|---|
| closed-loop bandwidth (ref -> yaw) | **1.0-1.9 Hz** (recommended 1.3 +- 0.5); -45 deg at ~1.0 Hz, -90 deg at 1.6-2.5 Hz, gain 0.31 at 3.1 Hz |
| equivalent delay | **~57 ms** from the low-band phase slope; 60-85 ms by a first-order+delay fit; conservative upper bound 0.12 s |
| steady-state lag | `e / omega_ref` = **0.084 s** in the 0.2-1.5 rad/s band (consistent with the phase method) |
| pointing error, slow targets | median 2-6 mrad (0.11-0.34 deg) -- "locked tight" |
| pointing error, fast spins | median 150-223 mrad (8.6-12.8 deg), p90 0.5-0.8 rad (29-46 deg) |
| error attribution | smooth target: **~90 % gimbal following lag**; violent target: the reference chain (6 rad/s slew + bridge filtering) takes 62 % |

## Our DR vs the measurement

* The twin drew `bandwidth_hz` from **0.6-4.0 Hz**; the real plant is **1.0-1.9 Hz**.  The range covers
  reality but the top half of it (2-4 Hz) is faster than this gimbal will ever be.
* The twin's `rate_max` (1.6-3.0 rad/s) covers the *achieved* real rates (p99 2.66, max 2.78 rad/s) but
  not the bridge's 6 rad/s *reference* slew limit -- which the real gimbal cannot follow either, and that
  is exactly where the logs put 62 % of the error on violent targets.
* The real loop's **60-120 ms equivalent delay** is not a separate term in the twin: the twin's lag comes
  from a first-order bandwidth plus the *vision* latency (5-120 ms).  At the measured 1.3 Hz the time
  constant alone is ~0.12 s, so the total lag is the right order -- but the split (plant vs vision) is not
  the real one, and the real actuation delay happens *after* the reference is computed.

## The policy under the measured bandwidth (`bandwidth_hz_range`)

`ChainVecCfg` now takes `bandwidth_hz_range` (default unchanged at 0.6-4.0 so every earlier experiment
reproduces).  Candidate `v47_warmfire_s5`, 3 seeds:

| scenario | spin 0 | spin 10 |
|---|---|---|
| twin nominal (0.6-4.0 Hz) | 9.70 / 0.681 | 5.17 / 0.438 |
| **measured (1.0-1.9 Hz)** | **9.69 / 0.679** | **5.02 / 0.428** |
| pessimistic lower half (0.6-1.3 Hz) | 9.27 / 0.663 | 4.71 / 0.412 |

The policy loses **nothing** from narrowing the bandwidth to the measured range (-0.01 / -0.15 hits per
episode) and only 4-9 % at the pessimistic lower half.  Its performance never depended on the
unrealistically fast end of the old range.

## Recommendation

1. **Narrow the training DR to the measured plant** for future arms: `bandwidth_hz_range = (1.0, 1.9)`
   (or 0.8-2.0 with a safety margin).  It costs nothing measured and removes a set of environments the
   real machine cannot be in.
2. **Model the actuation delay separately** if the policy ever has to lean on fast loop dynamics: the
   real 60-120 ms sits after the reference, while the twin's counterpart sits in the vision path.  This
   is a plant-model change, not a DR knob, and it should be validated against the same identification
   before it is used to retrain.
3. Keep the 6 rad/s reference slew limit in mind when reading the real logs: on violent targets most of
   the real error is the *reference chain*, not the policy or the gimbal.

## Reproduce

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY scripts/eval_real_conditions.py --checkpoint checkpoints/best_actor_v47_warmfire_s5.pt \
    --base_lead ring_track --out evaluation/reports/real_conditions_v47_s5.json
git show origin/main:analysis/agent_D_control.md | head -n 80
```
