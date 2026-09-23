"""Goal 12/13: the configured PnP-dropout band (0-10 %, burst 1-5) has to be *trained*, not assumed.

The twin used a fixed 2 % dropout rate scaled by `dr_scale`, so a policy never met the 5-10 % band
even though `configs/domain_randomization.yaml` and the acceptance table both ask about it.  The
MuJoCo dropout row exposed the cost on 2026-09-23: with the correction forced to zero the row reads
0.409, with the learned correction 0.091 -- the correction had never seen that regime.
"""

from __future__ import annotations

import sys
from pathlib import Path
import unittest

import torch

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv  # noqa: E402


class DropoutBandTest(unittest.TestCase):
    def _env(self, **kwargs) -> ChainVecEnv:
        cfg = ChainVecCfg(spin_rad_s=(10.0, 10.0), **kwargs)
        env = ChainVecEnv(num_envs=256, cfg=cfg, seed=3, device="cpu")
        env.reset()
        return env

    def test_default_keeps_the_fixed_rate(self):
        env = self._env()
        rates = env.dropout_rate
        self.assertTrue(torch.allclose(rates, torch.full_like(rates, 0.02)))

    def test_band_draws_per_environment_rates_inside_the_config_range(self):
        env = self._env(dropout_p_max=0.10)
        rates = env.dropout_rate
        self.assertGreater(float(rates.max()), 0.08)          # the band is actually used
        self.assertGreater(float(rates.std()), 0.01)          # and it is per-env, not one rate
        self.assertGreaterEqual(float(rates.min()), 0.0)
        self.assertLessEqual(float(rates.max()), 0.10 + 1e-6)

    def test_dr_scale_zero_switches_dropout_off(self):
        # DR0 (goal 13: "no randomisation") must stay clean even when the band is configured; the
        # pre-existing semantics were `dropout_p * dr_scale`, so DR0 means no dropout at all
        env = self._env(dropout_p_max=0.10, dr_scale=0.0)
        rates = env.dropout_rate
        self.assertTrue(torch.allclose(rates, torch.zeros_like(rates)))

    def test_higher_band_loses_more_frames(self):
        def invalid_rate(**kwargs) -> float:
            env = self._env(**kwargs)
            action = torch.zeros(env.num_envs, 4)
            action[:, 3] = -1.0
            total = 0.0
            for _ in range(200):
                _, _, _, _, _, info = env.step(action.numpy())
                total += 1.0 - float(info["measurement_valid_rate"])
            return total / 200.0

        base = invalid_rate()
        band = invalid_rate(dropout_p_max=0.25)
        self.assertGreater(band, base + 0.02)


if __name__ == "__main__":
    unittest.main()
