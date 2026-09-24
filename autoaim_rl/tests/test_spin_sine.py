"""Sinusoidal spin (goal §9 "variable spin"): the ring's rate follows base + amp*sin(2*pi*f*t)."""

from __future__ import annotations

from pathlib import Path
import sys
import unittest

import torch

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv  # noqa: E402


def _roll(cfg: ChainVecCfg, steps: int = 100) -> torch.Tensor:
    env = ChainVecEnv(num_envs=32, cfg=cfg, seed=3, device="cpu")
    env.reset()
    action = torch.zeros(env.num_envs, 4)
    action[:, 3] = -1.0
    spins = []
    for _ in range(steps):
        env.step(action.numpy())
        spins.append(env.spin.clone())
    return torch.stack(spins)


class SpinSineTest(unittest.TestCase):
    def test_default_is_unchanged(self):
        spins = _roll(ChainVecCfg(spin_rad_s=(7.0, 7.0), episode_seconds=2.0))
        self.assertTrue(torch.allclose(spins, torch.full_like(spins, 7.0)))

    def test_rate_follows_the_sine_and_stays_inside_the_envelope(self):
        spins = _roll(ChainVecCfg(spin_rad_s=(8.0, 8.0), spin_sine_amp_rad_s=12.0,
                                  spin_sine_hz=1.0, episode_seconds=2.0))
        self.assertGreaterEqual(float(spins.min()), -4.0 - 1e-3)
        self.assertLessEqual(float(spins.max()), 20.0 + 1e-3)
        # a full period at 1 Hz within the 1 s window: the rate must both rise well above and dip below
        # the nominal 8 rad/s
        self.assertGreater(float(spins.max()), 15.0)
        self.assertLess(float(spins.min()), 0.0)

    def test_net_phase_advance_over_a_period_is_the_nominal_rate(self):
        """sin integrates to zero, so one full period advances the phase by base * T."""

        cfg = ChainVecCfg(spin_rad_s=(10.0, 10.0), spin_sine_amp_rad_s=10.0, spin_sine_hz=1.0,
                          episode_seconds=2.0)
        env = ChainVecEnv(num_envs=8, cfg=cfg, seed=5, device="cpu")
        env.reset()
        action = torch.zeros(env.num_envs, 4)
        action[:, 3] = -1.0
        start = env.phase.clone()
        for _ in range(100):                       # 1 s at 100 Hz
            env.step(action.numpy())
        advance = (env.phase - start) * env.spin_dir
        self.assertTrue(torch.allclose(advance, torch.full_like(advance, 10.0), atol=0.15))


if __name__ == "__main__":
    unittest.main()
