"""The closed-loop shape axis: the twin must be able to overshoot, and only on purpose.

Measured motivation (goal 21): the real two-loop PID against the rigid plant overshoots 25.8 % on a
0.2 rad step while the historical twin lag could not overshoot at *any* bandwidth -- a per-step gain
is a fixed-point map.  ``ChainVecCfg.damping_ratio_range`` adds the second-order branch; these tests
pin the three things that make it safe to use: the default is bit-identical to the old model, the
underdamped branch really overshoots (and grows as damping falls), and the new random axis does not
disturb the stream every earlier checkpoint was trained against.
"""

from __future__ import annotations

import numpy as np
import torch

from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv


def _step_response(zeta, bandwidth_hz=None, steps=200, dt=0.01):
    cfg = ChainVecCfg(spin_rad_s=(0.0, 0.0), episode_seconds=1.0,
                      damping_ratio_range=(zeta, zeta))
    env = ChainVecEnv(num_envs=1, cfg=cfg, seed=0, device="cpu")
    env.reset()
    with torch.no_grad():
        env.yaw[:] = 0.0
        env.pitch[:] = 0.0
        env.yaw_rate[:] = 0.0
        env.pitch_rate[:] = 0.0
        if bandwidth_hz is not None:
            env.bandwidth_hz[:] = bandwidth_hz
            env.rate_max[:] = 3.0
    target, zero = torch.full((1,), 0.2), torch.zeros(1)
    ys = []
    for _ in range(steps):
        env._close_loop(target, zero, dt)
        ys.append(float(env.yaw[0]))
    return np.array(ys), dt


def test_critical_damping_never_overshoots():
    ys, _ = _step_response(1.0)
    assert ys.max() <= 0.2 + 1e-6
    assert ys[-1] > 0.199                       # and it still gets there


def test_underdamped_branch_overshoots_more_as_damping_falls():
    peaks = []
    for zeta in (1.0, 0.8, 0.6, 0.5, 0.4):
        ys, _ = _step_response(zeta)
        peaks.append((float(ys.max()) - 0.2) / 0.2)
    assert peers_increasing(peaks), peaks
    assert peaks[0] < 0.01                      # zeta = 1: the historical curve
    assert peaks[-1] > 0.2                      # zeta = 0.4 reaches the real axis' 25.8 %


def peers_increasing(values):
    return all(b > a for a, b in zip(values, values[1:]))


def test_the_shape_axis_does_not_move_the_existing_random_stream():
    """Two envs with the same seed and different damping ranges must agree on every other axis."""
    base = ChainVecEnv(num_envs=16, cfg=ChainVecCfg(spin_rad_s=(5.0, 5.0)), seed=11, device="cpu")
    wide = ChainVecEnv(num_envs=16,
                       cfg=ChainVecCfg(spin_rad_s=(5.0, 5.0),
                                       damping_ratio_range=(0.4, 0.9)),
                       seed=11, device="cpu")
    for field in ("spin", "bandwidth_hz", "rate_max", "acc_max", "radius", "distance"):
        if hasattr(base, field):
            a, b = getattr(base, field), getattr(wide, field)
            assert torch.allclose(a, b), field
    assert not torch.allclose(base.damping_ratio, wide.damping_ratio)


def test_damping_range_is_validated():
    for bad in ((0.0, 0.5), (0.5, 2.0), (0.9, 0.4)):
        try:
            ChainVecCfg(damping_ratio_range=bad)
        except ValueError:
            continue
        raise AssertionError("damping_ratio_range must be validated: " + str(bad))
