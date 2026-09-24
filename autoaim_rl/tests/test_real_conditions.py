"""The two config switches that let the twin reproduce the real machine's measured conditions.

Source: `analysis/NEAR_FAST_20260923.md` on `origin/main` (80 fps camera, 36-72 % usable frames,
0.90-0.93 s loss-of-sight segments).
"""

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


class RealConditionSwitchTest(unittest.TestCase):
    def test_default_camera_range_is_unchanged(self):
        cfg = ChainVecCfg()
        env = ChainVecEnv(num_envs=64, cfg=cfg, seed=5, device="cpu")
        env.reset()
        # 24-45 Hz against a 100 Hz control loop -> one frame every 2 to 4 steps
        periods = env.frame_period
        self.assertGreaterEqual(int(periods.min()), 2)
        self.assertLessEqual(int(periods.max()), 5)

    def test_camera_range_is_configurable(self):
        cfg = ChainVecCfg(camera_hz_range=(50.0, 50.0))
        env = ChainVecEnv(num_envs=64, cfg=cfg, seed=5, device="cpu")
        env.reset()
        self.assertTrue(torch.all(env.frame_period == 2))     # 50 Hz at 100 Hz control

    def test_outage_makes_the_measurement_invalid_for_the_configured_window(self):
        cfg = ChainVecCfg(spin_rad_s=(0.0, 0.0), outage_period_s=1.0, outage_len_s=0.4)
        env = ChainVecEnv(num_envs=64, cfg=cfg, seed=5, device="cpu")
        env.reset()
        action = torch.zeros(env.num_envs, 4)
        action[:, 3] = -1.0
        valid = []
        for _ in range(100):
            _, _, _, _, _, info = env.step(action.numpy())
            valid.append(float(info["measurement_valid_rate"]))
        # the outage window removes at least the fraction of frames it covers
        self.assertLess(sum(valid) / len(valid), 0.45)

    def test_outage_off_by_default(self):
        cfg = ChainVecCfg(spin_rad_s=(0.0, 0.0))
        env = ChainVecEnv(num_envs=64, cfg=cfg, seed=5, device="cpu")
        env.reset()
        self.assertEqual(cfg.outage_period_s, 0.0)
        action = torch.zeros(env.num_envs, 4)
        action[:, 3] = -1.0
        info = {}
        for _ in range(50):
            _, _, _, _, _, info = env.step(action.numpy())
        self.assertGreater(float(info["measurement_valid_rate"]), 0.2)


if __name__ == "__main__":
    unittest.main()
