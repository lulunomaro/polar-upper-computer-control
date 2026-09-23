"""The regime-specific correction price (goal §14/§24, `STATIC_GATE_20260924.md`).

The head's correction costs 0.75-2.2 hits per episode on a stationary target and earns its keep above
~2 rad/s; `--static_correction_penalty` prices |correction|^2 only while the target is not spinning, so
the two levers that failed (training *more* slow-band environments, v39 and v50) are replaced by one
that prices the pathology directly.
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


def _roll(env: ChainVecEnv, steps: int = 20) -> dict:
    action = torch.zeros(env.num_envs, 4)
    action[:, 0] = 0.3          # a large correction the penalty should price
    action[:, 3] = 1.0
    info = {}
    for _ in range(steps):
        _, _, _, _, _, info = env.step(action.numpy())
    return info


class StaticCorrectionPenaltyTest(unittest.TestCase):
    def _info(self, **kwargs) -> dict:
        cfg = ChainVecCfg(spin_rad_s=(0.0, 0.0), **kwargs)
        env = ChainVecEnv(num_envs=32, cfg=cfg, seed=3, device="cpu")
        env.reset()
        return _roll(env)

    def test_default_is_off_and_does_not_change_the_reward(self):
        base = self._info()
        explicit_zero = self._info(static_correction_penalty=0.0)
        self.assertAlmostEqual(base["mean_episode_reward"], explicit_zero["mean_episode_reward"])
        self.assertAlmostEqual(float(base.get("reward_static_correction", 0.0)), 0.0)

    def test_penalty_is_charged_on_a_static_target(self):
        taxed = self._info(static_correction_penalty=5.0)
        base = self._info()
        self.assertLess(taxed["mean_episode_reward"], base["mean_episode_reward"])
        self.assertLess(float(taxed["reward_static_correction"]), 0.0)

    def test_penalty_is_not_charged_on_a_fast_spinner(self):
        cfg = ChainVecCfg(spin_rad_s=(10.0, 10.0), static_correction_penalty=5.0)
        env = ChainVecEnv(num_envs=32, cfg=cfg, seed=3, device="cpu")
        env.reset()
        info = _roll(env)
        self.assertAlmostEqual(float(info.get("reward_static_correction", 0.0)), 0.0, places=9)


if __name__ == "__main__":
    unittest.main()
