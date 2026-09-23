# Running the trained actor on the robot: what was missing, and what is missing on the robot side

Written 2026-09-24 for goal §26 (NUC runtime) and §27 (shadow mode).

## The two contracts in this repository

| | goal-spec stack (what this work trained) | NUC deployment stack (already on the robot) |
|---|---|---|
| environment | `gimbal_lab/envs/chain_vec_env.py` | `isaac/autoaim/autoaim_vec.py` |
| observation | **21** numbers: one plate (`meas xyz`, `sin/cos(armor_yaw)`, `confidence`, `valid`, `age`) + gimbal + shooter + previous action (`common/observations/builder.py`) | **50** numbers: `base(7) + 4 plates x 10 features + last_action(3)` (`sim2real/autoaim_pipeline.py::build_obs`) |
| training entry | `scripts/train_recurrent_ppo.py` | `isaac/autoaim/train_autoaim_ppo.py` |
| artefacts | `checkpoints/best_actor.pt`, `exports/actor.onnx` | `deploy/autoaim_actor_isaac_rl_v*.onnx`, `deploy/autoaim_actor_bc_v*.onnx` |
| evaluation | `evaluation/reports/FINAL_VERDICT.md` (twin + MuJoCo + OOD) | `isaac/autoaim/tests/`, `deploy/` benches |

They are **not interchangeable**: the 21-dim actor cannot be dropped into `sim2real/autoaim_pipeline.py`
(it would be handed a 50-dim vector) and the 50-dim actor cannot be scored by `eval_checkpoint.py`.
That is not a bug in either stack, but it means "the policy is deployed" needs an explicit bridge.

## What this work now provides: `deployment/pnp_bridge.py`

`deployment/shadow_mode.py` (§27) could record RL-vs-traditional tuples, but nothing produced the RL
half of a tuple on real measurements.  `PnpActorBridge` is that producer:

```python
bridge = PnpActorBridge("exports/actor.onnx", base_lead="ring_track")
cmd = bridge.step(now, PlateSample(position_m, armor_yaw_rad, confidence, capture_t),
                  yaw, pitch, yaw_rate, pitch_rate, bullet_speed_mps)
# cmd.yaw_ref, cmd.pitch_ref -> the PID layer
# cmd.fire                  -> the trigger (already gated: fresh frame + 3 deg + 0.1 s cooldown)
# cmd.delta / cmd.obs       -> shadow logging
```

It rebuilds the **exact** 21-dim observation the actor was trained on (`ObservationBuilder`, the same
class the training environment and the MuJoCo harness use), carries the GRU hidden state across ticks,
reconstructs the analytic `ring_track` lead from measurements only (centre = plate - R * normal,
phase/omega from consecutive frames -- never from simulator truth), solves the ballistic problem and
passes everything through `deployment/safety.py`.  It actuates nothing: the caller decides whether to
send the command (stage 2/3) or only log it (stage 1).

Contract details it deliberately honours (each one cost real performance today when it was wrong):
`target_valid` = "a new frame arrived on this tick" (not "the held sample is young"); `confidence` =
`clip(1 - range/12, 0.05, 0.99)` while fresh and `0` while holding; `measurement_age` grows while
holding and saturates at the training ceiling 0.12 s; the trigger needs a fresh frame.

Verification: `tests/test_phase26_pnp_bridge.py` (8 tests) -- the built observation is compared
field-for-field against a direct `ObservationBuilder` call, a held frame keeps the measurement but
reports `valid=0`/`confidence=0` with a growing age, the bridge holds and never fires without any
measurement, the safety layer clamps a 9 m runaway correction to 0.5 m, the trigger opens only on a
fresh frame with the bore inside the gate, the hidden state is carried and cleared by `reset()`, the
shadow fields are produced, and the **real ONNX** runs a 60-tick spinning-plate stream end to end.

## What the robot side still has to supply

Two fields the NUC pipeline currently throws away:

1. **`armor_yaw` per plate.**  `sim2real/autoaim_pipeline.py` calls `cv2.solvePnP` and keeps only
   `tvec` (line ~220: `ok, rvec, tvec = cv2.solvePnP(...)`, then `return self.mount @ tvec.flatten()`).
   The plate normal is exactly what `rvec` encodes, and the actor needs `sin/cos(armor_yaw)` to place
   the ring centre for its lead.  Keep `rvec`, convert with `cv2.Rodrigues`, and store the normal's
   yaw on `PlateTrack`.
2. **Per-plate confidence.**  `Detection.score` is available but `PlateTrack` does not carry it; the
   actor's `confidence` input is the range proxy `clip(1 - range/12, ...)`, so either compute that in
   the pipeline (cheapest, matches training exactly) or record the detector score and accept a
   different input distribution -- the first option is the one that preserves the contract.

 Both are additions to `PlateTrack` (`armor_yaw: float = 0.0`, `confidence: float = 0.0`) plus three
 lines in the PnP call; nothing else in the traditional path has to change, so §27 shadow mode can run
 the RL in parallel without touching the controller that currently drives the gimbal.
 
 `deployment.pnp_bridge.track_to_sample(track, now)` is that adapter: it returns `None` for an unseen
 or stale track, computes the training contract's range-derived confidence when the track carries none,
 and raises a loud `AttributeError` *naming the fix* when `armor_yaw` is missing instead of silently
 substituting a guess.  Four tests cover it (`tests/test_phase26_pnp_bridge.py`).

## Honest limits

* The bridge is verified against synthetic streams and the exported ONNX, not against a recorded
  robot log -- the same external dependency as §30 (`real_to_sim` calibration).
* It reconstructs the `ring_track` lead from measurements; the traditional pipeline's own lead
  estimator stays separate, so the two aim points in a shadow record are directly comparable.
* If the team prefers a single contract instead of a bridge, the alternative is to retrain this
  workstream's recipe inside `isaac/autoaim/autoaim_vec.py` (50-dim).  That is a real option, but it
  would discard the §19/§22 evidence chain built around the 21-dim contract, so the bridge is the
  shorter path to "the trained policy runs on the robot".
