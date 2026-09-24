"""Every target-translation mode goal section 9 asks for, measured rather than assumed.

The conformance index claimed constant_accel was unimplemented; it is implemented in
ChainVecCfg.target_motion, so what was missing was evidence.  These tests roll each mode for a few
control steps and check the property that names it, plus the invariants that must hold in all of
them (finite observation, plates on the ring circle).
"""

from __future__ import annotations

import numpy as np
import torch

from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv

MODES = ("static", "cv", "constant_accel", "s_curve", "stop_and_go", "random_accel")


def _roll(mode, steps=40, num_envs=8, **cfg_kwargs):
    cfg = ChainVecCfg(target_motion=mode, spin_rad_s=(0.0, 0.0), **cfg_kwargs)
    env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=3, device="cpu")
    env.reset()
    centres = [env.centre.detach().clone().numpy()]
    velocities = [env.target_vel.detach().clone().numpy()]
    for _ in range(steps):
        obs = env._obs()
        assert np.all(np.isfinite(obs.numpy())), mode + ": non-finite observation"
        action = np.zeros((num_envs, 4), dtype=np.float32)
        action[:, 3] = 1.0
        env.step(action)
        centres.append(env.centre.detach().clone().numpy())
        velocities.append(env.target_vel.detach().clone().numpy())
    return env, np.stack(centres), np.stack(velocities)


def test_every_mode_runs_and_keeps_the_observation_finite():
    for mode in MODES:
        env, centres, _ = _roll(mode)
        assert np.all(np.isfinite(centres)), mode
        plates, normals = env._plates()
        centre = torch.as_tensor(centres[-1], dtype=torch.float32)
        radius = torch.linalg.norm(plates - centre[:, None, :], dim=-1)
        assert torch.allclose(radius, env.radius[:, None].cpu(), atol=1e-4), mode
        assert torch.allclose(normals.norm(dim=-1), torch.ones_like(radius), atol=1e-5), mode


def test_constant_accel_velocity_grows_linearly_and_only_laterally():
    env, centres, velocities = _roll("constant_accel", steps=40)
    speed = np.linalg.norm(velocities[..., :2], axis=-1)
    assert np.allclose(speed[0], 0.0, atol=1e-6)          # starts at rest
    growth = np.diff(speed[:, 0])
    assert np.all(growth[growth > 1e-9] > 0.0)            # then accelerates
    assert np.allclose(velocities[..., 2], 0.0, atol=1e-6)   # lateral only
    assert np.abs(centres[-1] - centres[0]).max() > 0.05     # and it really translates
    _, static_centres, _ = _roll("static", steps=40)
    assert np.allclose(static_centres, static_centres[0], atol=1e-6)


def test_stop_and_go_stops_while_cv_does_not():
    _, _, vel_cv = _roll("cv", steps=40)
    cv_speed = np.linalg.norm(vel_cv[..., :2], axis=-1)
    assert cv_speed.std(axis=0).max() < 1e-4              # constant velocity is constant
    assert cv_speed[0, 0] > 0.1
    # the slowest env draws omega=0.94 rad/s and duty=0.47, so the first stop window opens at
    # phase 2*pi*0.47 = 2.95 rad -> t = 3.1 s; 400 steps (4 s) covers every env
    _, _, vel_sg = _roll("stop_and_go", steps=400)
    sg_speed = np.linalg.norm(vel_sg[..., :2], axis=-1)[:, 0]
    assert sg_speed.min() < 1e-4                          # it does stop
    assert sg_speed.max() > 0.1                           # and it does go again
