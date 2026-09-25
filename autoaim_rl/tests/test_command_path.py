"""The command path is part of the plant (goal §11's four latency channels, §12/§13's CAN delay).

The NUC's control loop was measured at 19-20 Hz (``configs/domain_randomization.yaml``
``command_path.control_hz``), so the firmware *holds* each reference for ~50 ms and the command crosses
ROS -> CAN -> firmware with another 0-30 ms.  Both engines used to feed the policy's reference straight into
the loop at the 100 Hz control tick, i.e. the actuator never saw a held command.

Measured cost of turning it on (delivered arm, as-scored protocol / harness on the grid): twin Static
0.668 -> 0.688, 10 rad/s 0.371 -> 0.433, 20 rad/s 0.401 -> 0.411; harness ONNX 0.854 -> 0.864 (20 Hz) /
0.885 (50 Hz + 20 ms).  So the real command path is *not* a performance cliff -- the slower command acts as a
low-pass on a noise-driven reference -- but it is the world the robot lives in, and the axis has to be
scorable.  ``(0.0, 0.0)`` keeps the historical behaviour byte for byte (no RNG draw, no latch).
"""

from __future__ import annotations

import sys
from pathlib import Path

import torch

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv      # noqa: E402


def _env(**kwargs) -> ChainVecEnv:
    env = ChainVecEnv(num_envs=4, cfg=ChainVecCfg(base_lead="ring_track", **kwargs), seed=1, device="cpu")
    env.reset()
    return env


def _push(env, k: int):
    yaw = torch.full((env.num_envs,), float(k))
    pitch = torch.zeros(env.num_envs)
    out_yaw, out_pitch = env._command_path(yaw, pitch)
    return out_yaw, out_pitch


def test_the_axis_is_off_by_default_and_passes_the_reference_through():
    """Off must mean off: no latch, no history, and -- because ``_scaled`` consumes the generator even at
    zero width -- no extra RNG draw, or every recorded artefact shifts (measured: Static 0.668 -> 0.707)."""

    env = _env()
    assert int(env.cmd_steps.max()) == 1 and int(env.cmd_steps.min()) == 1
    assert int(env.cmd_latency_steps.max()) == 0
    yaw = torch.arange(4.0)
    out_yaw, out_pitch = env._command_path(yaw, torch.zeros(4))
    assert torch.equal(out_yaw, yaw) and torch.equal(out_pitch, torch.zeros(4))


def test_the_hold_keeps_the_reference_for_the_command_period():
    env = _env(command_period_s=(0.05, 0.05))
    assert int(env.cmd_steps.min()) == 5 and int(env.cmd_steps.max()) == 5
    applied = [float(_push(env, k)[0][0]) for k in range(12)]
    changes = [k for k in range(1, 12) if applied[k] != applied[k - 1]]
    assert changes == [5, 10], (applied, changes)


def test_the_transport_delay_applies_an_older_command():
    env = _env(command_period_s=(0.05, 0.05), cmd_latency_s=(0.02, 0.02))
    assert int(env.cmd_latency_steps.min()) == 2
    applied = [float(_push(env, k)[0][0]) for k in range(12)]
    # at each latch the applied command is the one from two ticks earlier (the transport), not the newest
    assert applied[0] == 0.0 and applied[5] == 3.0 and applied[10] == 8.0, applied

def _tracker_env(capture_t: bool, latency: float = 0.06):
    import numpy as np

    env = ChainVecEnv(num_envs=4, cfg=ChainVecCfg(base_lead="ring_track", spin_rad_s=(10.0, 10.0),
                                                  min_latency_s=latency, max_latency_s=latency,
                                                  ring_track_capture_t=capture_t),
                      seed=1, device="cpu")
    env.reset()
    action = np.zeros((4, 4), np.float32)
    for _ in range(40):
        env.step(action)
        # wait until the delay buffer is deep enough that `late` really is the configured latency (on the
        # first tick the history holds one entry, so the delay is clamped to zero)
        if bool(env.meas_valid[0]) and len(env.sensor_history) > int(env.latency_steps[0]):
            return env
    raise AssertionError("no frame arrived")


def test_the_coast_can_be_anchored_at_the_exposure_time():
    """Goal 11: a delayed frame must not be treated as current.

    Anchored at the arrival tick (the delivered arm's behaviour) the lead lags by exactly the vision
    latency, and a 4-plate ring folds that lag modulo 90 deg.  Measured at 10 rad/s with a 30 ms latency:
    the analytic base reads 0.316 anchored at arrival against 0.409 anchored at the exposure time, and the
    base's swing over 5-120 ms shrinks from 0.155 to 0.062 (docs/LATENCY_CURVE_20260926.md).  Fixing it is
    a task change -- the delivered actor was trained against the lagged base -- so the default stays False.
    """

    off = _tracker_env(capture_t=False)
    assert abs(float(off.trk_anchor_t[0]) - float(off.t[0])) < 1e-6
    on = _tracker_env(capture_t=True)
    assert abs((float(on.t[0]) - float(on.trk_anchor_t[0])) - 0.06) < 1e-6, (
        float(on.t[0]), float(on.trk_anchor_t[0]))
    assert abs(float(on.trk_anchor_t[0]) - float(on.meas_capture_t[0])) < 1e-6
