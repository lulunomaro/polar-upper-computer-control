# Routing between the seeds by spin rate: also a negative result, and it points at the estimator

`ENSEMBLE_MUJOCO_20260924.md` showed that *averaging* two good policies is worse than either, because
their corrections point in slightly different directions.  The obvious next idea is to **choose** instead
of average: the seeds are strong in different regimes (`v47_warmfire_s5`: 0.722 static / 0.537 at
10 rad/s; `v46_warmfire_s7`: 0.588 at 20 rad/s against s5's 0.439), so a selector keyed on the measured
spin rate should keep each one's strength.

`deployment/regime_selector.py` implements exactly that, deployable-side: it estimates the spin rate from
the observation the actor already receives (`sin/cos(armor_yaw)` are fields 3-4 of the shared layout) with
`common.estimators.RotationRateEstimator`, runs **both** members every step so each keeps its own GRU
hidden state warm, and returns the selected member's action.  Measured in MuJoCo (3 seeds x 6 s), slow
member = `v47_warmfire_s5`, fast member = `v46_warmfire_s7`:

| threshold | static | 10 rad/s | 20 rad/s |
|---|---|---|---|
| 5 rad/s | 0.634 | 0.501 | 0.473 |
| 8 rad/s | 0.645 | 0.484 | 0.510 |
| **s5 alone** | **0.722** | **0.537** | 0.439 |
| s7 alone | 0.387 | 0.440 | **0.588** |

The selector lands **between** the members on every row instead of on the better one: at spin 0 it should
be reading s5's number (0.722) and reads 0.645; at 20 rad/s it should be reading s7's (0.588) and reads
0.510.  Switching costs more than the regime specialisation gains.

## Why, and what it means

### The probe that settles it: ω is not observable from the actor's contract

The router was instrumented to log its own estimate next to the true spin (MuJoCo, 6 s per row):

| true spin | estimated median | p05 | p95 |
|---|---|---|---|
| 0 rad/s | 0.00 | -5.97 | +4.61 |
| 5 rad/s | 0.13 | -7.10 | +6.29 |
| 10 rad/s | 0.16 | -7.48 | +6.50 |
| 20 rad/s | -0.44 | -6.99 | +7.26 |

The estimate carries **no information about the true spin** -- median ~0 and a +-7 rad/s spread whether
the ring turns at 0 or at 20 rad/s.  Feeding the estimator only *fresh* frames (which the first version
got wrong, sampling the repeated facing on every control step and biasing the rate low) does not change
that, because the problem is not the estimator's maths: the observation's `sin/cos(armor_yaw)` is the
facing of *whichever plate the PnP reported*.  With four identical plates the reported facing jumps by
the armour spacing whenever the association changes, and the observation carries **no plate identity** to
disambiguate it.  The true ring rotation is therefore not recoverable from the actor's 21 numbers.

This also explains why the twin's own `ring_track` base works while every deployment-side rule built on
the *observation* fails: the base tracks the ring's phase and ω with simulator-side plate identity, which
the actor itself never sees.

The router's only input is the spin estimate, and the same estimate is the weak link in three separate
experiments now:

1. the **static gate** (0.9 s / 1.5 rad/s thresholds) improved by +0.009 in MuJoCo where the *truth* ω
   promised +0.74 in the twin (`STATIC_GATE_20260924.md`);
2. the **mean ensemble** cannot exploit regime strengths by construction (`ENSEMBLE_MUJOCO_20260924.md`);
3. this **selector** under-performs both of its members, which is what a noisy router does.

The common cause is that ω is inferred from the reported plate facing (`armor_yaw`), which jumps by the
armour spacing whenever the association changes -- the estimator is robust to a *single* bad sample
(`tests/test_estimators.py`) but not to a burst of reassociations, which is exactly what a spinning ring
produces.

So the remaining upside on the table -- about +0.05 on the static row and +0.15 at 20 rad/s, if the
selector could route cleanly -- is **gated behind the tracker's rotation-rate estimate, not behind the
policy**.  That is a perception/tracker improvement (multi-frame plate association + a phase fit, i.e. the
piece `analysis/agent_D_control.md` on main also calls for), and it is the single highest-value item left
on this line.

## The concrete next iteration this justifies (a contract change, not a tuning change)

* **Add a rotation-rate channel (or a plate identity) to the observation** and retrain.  The tracker on the
  robot *does* know which plate it associated (the bridge consumes `armor_id`), so the rate can be
  estimated upstream and handed to the actor the same way `measurement_age` is.  With that channel the
  policy can learn the static/fast regimes itself -- which is exactly what the three failures above could
  not do from outside, and what goal §3 calls for ("let the recurrent network estimate it from the
  sequence" only works if the sequence is unambiguous).
* Until then the delivery stands as measured: one policy, `v47_warmfire_s5`, with the regime handling it
  already has.  Every ω-dependent deployment rule (static gate, regime selector, mean ensemble) is
  documented as a negative result with the same root cause, so the next session does not re-try them.

## Reproduce

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY scripts/eval_ensemble_mujoco.py --onnx exports/actor.onnx exports/actor_v46_warmfire_s7.onnx \
    --base_lead ring_track --select-omega 5.0 --seeds 0 1 2 \
    --out evaluation/reports/selector_s5_s7_5.0.json
```
