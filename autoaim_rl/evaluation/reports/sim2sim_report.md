# Sim2Sim difference report (Isaac/twin vs MuJoCo)

One frozen policy on one scenario table; only the physics engine differs.  MuJoCo uses the
same MJCF asset and the same PID / observation / ballistic code, so a gap is an
engine-or-model gap, not two different toy models.

Sources: twin and MuJoCo columns both from `eval_best_actor.json`
(policy `checkpoints\best_actor.pt`, `scored_with` = `{"base_lead": "ring_track", "dr_extra": false, "two_plate_frac": 0.0, "spin_accel_max": 0.0, "static_frac": 0.0, "dropout_p_max": 0.0, "dropout_p": null, "target_motion": "static", "near_frac": 0.0, "far_frac": 0.25, "damping_ratio_range": [1.0, 1.0]}`),
so the twin columns describe the *same* checkpoint the MuJoCo columns do.

| scenario | twin RL | twin Delta=0 | MuJoCo RL (learned fire) | MuJoCo Delta=0 | gap |
|---|---|---|---|---|---|
| spin_0_rad_s | 0.539 | 0.636 | 0.625 | 0.652 | +0.086 |
| spin_5_rad_s | 0.365 | 0.380 | - | - | - |
| spin_10_rad_s | 0.403 | 0.393 | 0.520 | 0.399 | +0.117 |
| spin_15_rad_s | 0.388 | 0.388 | - | - | - |
| spin_20_rad_s | 0.397 | 0.393 | 0.400 | 0.389 | +0.003 |

Row mean (twin-only rows excluded): twin RL 0.418, twin Delta=0 0.438; over the 3 rows MuJoCo also
ran, MuJoCo RL 0.515.


Isaac Lab execution-chain acceptance (`isaac_gimbal_chain.json`):
- torque probe: 2.47 rad/s^2 (0.5 N m)
- constant-reference p95: yaw 0.054 deg / pitch 1.244 deg
- observation: 21-D, finite=True

## Baselines (goal 19, same env / same gate / same frozen point)

| scenario | A: CV lead | B: ring model | Z: Delta=0 | RL |
|---|---|---|---|---|
| spin_0_rad_s | 0.768 | 0.783 | 0.783 | 0.549 |
| spin_5_rad_s | 0.308 | 0.363 | 0.363 | 0.342 |
| spin_10_rad_s | 0.313 | 0.388 | 0.388 | 0.393 |
| spin_15_rad_s | 0.337 | 0.398 | 0.398 | 0.404 |
| spin_20_rad_s | 0.408 | 0.457 | 0.457 | 0.416 |

Read (generated from the JSON): scenario mean A=0.427, B=0.478, Z(Delta=0)=0.478, RL=0.421.
Baseline B limitation: at 10 rad/s it re-associates roughly every ~5 frames, so the
pure nearest-neighbour fit degrades towards Baseline A (a full solution needs a
rotation model with multi-hypothesis tracking, i.e. the reference EKF).

## Conclusions (from evidence, not expectation)

1. Learned fire: MuJoCo ran 59 shots / 30 hits; the same ONNX pooled 58 shots / 26 hits in the twin bundle.
2. Row mean over the shared rows: twin RL 0.418 vs MuJoCo RL 0.515.
3. Delta=0 ablation: twin mean head -0.020 (policy minus its own analytic base) -- read it before claiming the correction helps.
4. Anything below is only valid for the scenario table above; the sinusoidal and
   OOD rows live in SPIN_SINE_MUJOCO_20260924.md / robustness_report.md.
