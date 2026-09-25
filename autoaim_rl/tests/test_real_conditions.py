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
    def test_spurious_target_model_is_off_by_default(self):
        cfg = ChainVecCfg(spin_rad_s=(0.0, 0.0))
        env = ChainVecEnv(num_envs=32, cfg=cfg, seed=5, device="cpu")
        env.reset()
        self.assertEqual(cfg.spurious_rate_per_s, 0.0)
        self.assertTrue(torch.all(env.spurious_left == 0.0))

    def test_spurious_target_model_matches_the_measured_rate_and_amplitude(self):
        """Duty cycle from rate x duration, amplitude median, and the >90 deg tail."""

        cfg = ChainVecCfg(spin_rad_s=(0.0, 0.0), spurious_rate_per_s=11.27 / 60.0)
        env = ChainVecEnv(num_envs=256, cfg=cfg, seed=7, device="cpu")
        env.reset()
        action = torch.zeros(env.num_envs, 4)
        action[:, 3] = -1.0
        active_steps, amplitudes = 0, []
        for _ in range(200):
            _, _, _, _, _, info = env.step(action.numpy())
            active = env.spurious_left > 0.0
            active_steps += int(active.sum())
            amplitudes.append(env.spurious_amp[active].clone())
        duty = active_steps / (200 * env.num_envs)
        # 11.27/min = 0.188/s with a 130 ms median duration -> a few percent of the time
        self.assertGreater(duty, 0.01)
        self.assertLess(duty, 0.08)
        amps = torch.cat([a for a in amplitudes if a.numel()])
        self.assertGreater(amps.numel(), 100)
        median_deg = float(torch.rad2deg(amps).median())
        self.assertGreater(median_deg, 10.0)
        self.assertLess(median_deg, 45.0)
        self.assertGreater(float((torch.rad2deg(amps) > 90.0).float().mean()), 0.005)

    def test_spurious_target_rate_band_is_per_environment(self):
        """The measured *rate* is an interval (11.27/min operating, 49.1/min locked): one run should cover it.

        Same band semantics as the dropout axis -- with `spurious_rate_max` unset the rate is the scalar and
        the random stream is untouched, so every earlier seeded run reproduces.
        """

        scalar = 11.27 / 60.0
        locked = 49.1 / 60.0
        cfg = ChainVecCfg(spin_rad_s=(0.0, 0.0), spurious_rate_per_s=scalar, spurious_rate_max=locked)
        env = ChainVecEnv(num_envs=256, cfg=cfg, seed=11, device="cpu")
        env.reset()
        rates = env.spurious_rate
        self.assertGreaterEqual(float(rates.min()), scalar - 1e-6)
        self.assertLessEqual(float(rates.max()), locked + 1e-6)
        self.assertGreater(float(rates.max() - rates.min()), 0.3 * (locked - scalar),
                           "the band has to actually spread the environments")

        fixed = ChainVecEnv(num_envs=32, cfg=ChainVecCfg(spin_rad_s=(0.0, 0.0),
                                                         spurious_rate_per_s=scalar),
                            seed=11, device="cpu")
        fixed.reset()
        self.assertTrue(torch.allclose(fixed.spurious_rate, torch.full_like(fixed.spurious_rate, scalar)))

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
