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
