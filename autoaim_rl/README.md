# RL auto-aim for the RoboMaster sentry (Isaac Lab)

## Local audit update — 2026-09-23

The results below are historical simulation results, not deployment acceptance.
The latest shipped policy is v13; v10 remains a historical comparison. The local audit
fixed detector RGB/dtype handling, tracker timestamps/association, frame coordinates,
FIFO growth, normalized time, and nonfinite/stale-output handling. See
[`docs/AUDIT_20260923.md`](docs/AUDIT_20260923.md) for evidence and remaining gaps.

The deployment pipeline now separates `observe_positions()` (one new capture) from
`command()` (one policy tick). This permits reuse of C++ PnP geometry without running
a second YOLO detector. The C++ publisher and ROS deployment adapter are **not yet
connected or verified**. Do not replay cached detections through `update()`.

Portable local checks (NumPy, OpenCV and onnxruntime; no torch/Isaac required):

```powershell
python -m unittest discover -s autoaim_rl/isaac/autoaim/tests -p '*pipeline*.py'
python -m unittest discover -s autoaim_rl/isaac/autoaim/tests -p test_autoaim_core.py
python autoaim_rl/isaac/autoaim/bench_pipeline_inference.py
```

Perception and control integration contract:

```python
pipe = AutoAimPipeline(None, "autoaim_rl/deploy/autoaim_actor_isaac_rl_v13.onnx")
# Exactly once per NEW image, using its synchronized capture pose and timestamp:
pipe.observe_positions(positions_in_bore_metres, capture_t, capture_yaw, capture_pitch_up)
# Separately, at the control-loop rate (same monotonic clock):
cmd = pipe.command(now, yaw, pitch_up, yaw_rate, pitch_rate_up)
```

Pitch is positive **up** in the policy; RMCS feedback/commands in this project use
positive **down**, so its adapter must convert pitch and pitch rate in both directions.
The capture pose and control pose must share one zero reference. This interface models
yaw/pitch only and a fixed muzzle origin; moving-base translation, roll and camera-to-muzzle
translation still need an explicit synchronized transform. Tracks use world coordinates
internally; the low-level `update_tracks()` therefore accepts world positions.
Call these stateful methods on one consumer thread; pass immutable timestamped frames
from the perception worker, rather than modifying the pipeline concurrently.

Commands expire after `fresh_s` (default 0.2 s) without a new measurement even while
the track remains retained for `hold_s`. Neither method publishes motor or firing commands.
The local test suite is a deployment-logic check, not a full training regression.

Reinforcement-learning auto-aim trained **in Isaac Lab on this machine**, referenced against the
Nanjing University of Science and Technology open-source stack
([`Alliance-Algorithm/rmcs_auto_aim_v2`](https://github.com/Alliance-Algorithm/rmcs_auto_aim_v2)).
That reference project is *classical* (YOLO detector -> PnP -> EKF tracker -> analytic fire control,
no RL); here the RL policy replaces the tracker + fire-control half and consumes the same
detector/PnP output.

## Results (4096 environments, 6 s episodes, deterministic evaluation)

| policy | hit rate | hits / env / episode | aim error |
|---|---|---|---|
| analytic fire control (reference-style baseline) | 39.9% | 14.5 | 1.67 deg |
| **`deploy/autoaim_actor_isaac_rl_v10.onnx`** (Isaac Lab residual RL, recommended) | **42.0%** | 14.1 | 1.53 deg |
| `deploy/autoaim_actor_bc_v6.onnx` (feed-forward, simplest) | 40.0% | 13.5 | 1.69 deg |
| ground-truth chase controller (upper bound, not deployable) | 56-65% | 22-24 | 0.77 deg |

The shipped ONNX is verified two ways: numerically against PyTorch (max abs error 1.5e-05) and
end to end by driving the simulator with onnxruntime (**42.6%** hit rate).

## Layout

```
autoaim_rl/
  isaac/autoaim/        training environment, trainers, benchmarks, deployment tooling
  isaac/autoaim/tests/  32 unit tests (env semantics, DR, deployment contract)
  sim2real/             YOLO + RL inference chain for the real robot
  deploy/               exported ONNX policies (+ sidecar JSON with the I/O contract)
  docs/                 delivery doc, DR provenance, acceptance record
```

## Quick start

```bash
# unit tests (32)
.venv-isaaclab/Scripts/python -m unittest discover -s autoaim_rl/isaac/autoaim/tests

# run the real inference chain once: image -> YOLO -> PnP -> tracker -> policy
.venv-isaaclab/Scripts/python autoaim_rl/isaac/autoaim/demo_yolo_rl_chain.py

# retrain from scratch: analytic teacher -> behaviour cloning -> Isaac Lab PPO (residual)
.venv-isaaclab/Scripts/python autoaim_rl/isaac/autoaim/train_autoaim_bc.py --teacher_k 4 --out logs/autoaim_bc.pt
.venv-isaaclab/Scripts/python autoaim_rl/isaac/autoaim/train_autoaim_ppo.py --num_envs 4096 \
    --max_iterations 150 --obs_history 5 --residual_aim --zero_rate_head \
    --init_actor logs/autoaim_bc.pt --actor_std 0.02 --freeze_actor_iters 30 \
    --learning_rate 1e-5 --entropy_coef 0.0 --headless
```

## Deployment contract (short version)

* Observation: **5 stacked frames x 50 features** (oldest first), see the sidecar JSON for the full
  field layout; action: `[yaw_rate_fraction, pitch_rate_fraction, fire]` where the fractions are
  multiplied by the axis' measured maximum rate.
* The analytic fire-control base law is **folded into the ONNX** -- do not add it again.
* Safety gates that must stay in the real system: no firing while `tracking` is false, 0.3 s command
  timeout, output/rate limiting, NaN guards, hold-then-search after target loss.
* **Calibrate before flight**: bullet speed (a 20% error costs ~11 points of hit rate), gimbal
  latency, armour geometry, IMU zero.

## Known limitations

1. The "vision" input is the detector/PnP/tracker output (as in the reference stack), not raw
   pixels. Feeding raw camera images end to end would need an RTX-camera + CNN policy line.
2. The pretrained YOLO detectors in the reference repo **do not transfer to Isaac renders**
   (appearance domain gap) -- calibrating the perception statistics needs *real* camera frames.
3. All numbers above come from simulation; sim2real validation is still pending.

Full details: `docs/AUTOAIM_DELIVERY.md`, `docs/AUTOAIM_ACCEPTANCE_20260922.md`,
`docs/AUTOAIM_DR_FROM_REAL_LOGS.md`.
