"""Contract tests for the VecEnv layer (frame stacking, teacher, residual aim)."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from autoaim_vec import DrCfg  # noqa: E402
from autoaim_vecenv import AutoAimVecEnv, base_aim_action, obs_proportional  # noqa: E402

CLEAN = DrCfg(enabled=False)


class FrameStackTests(unittest.TestCase):
    def test_teacher_uses_the_newest_frame_only(self):
        """Regression: the teacher read a *fixed* offset into the observation.

        With 5 stacked frames that offset landed on the oldest frame, so the base law ran on
        ~150 ms stale data and disagreed with the base law folded into the exported ONNX graph
        (which slices the newest frame).  Same actions -> same states -> the teacher's action must
        be identical for history 1 and history 5.
        """

        a = AutoAimVecEnv(num_envs=16, device="cpu", dr=CLEAN, seed=3, obs_history=1)
        b = AutoAimVecEnv(num_envs=16, device="cpu", dr=CLEAN, seed=3, obs_history=5)
        a.reset()
        b.reset()
        for step in range(50):
            ta, tb = obs_proportional(a), obs_proportional(b)
            self.assertLess(float((ta - tb).abs().max()), 1e-6,
                            f"teacher differs at step {step}: history changed its input frame")
            act = torch.where(ta[:, 2:3] > 0, torch.ones_like(ta[:, :1]), -torch.ones_like(ta[:, :1]))
            a.step(torch.cat((ta[:, :2] * 0.0, act), dim=-1))
            b.step(torch.cat((tb[:, :2] * 0.0, act), dim=-1))

    def test_base_aim_action_matches_obs_proportional(self):
        env = AutoAimVecEnv(num_envs=8, device="cpu", dr=CLEAN, seed=5, obs_history=3)
        env.reset()
        newest = env.get_observations()["policy"][:, -env.core.obs_dim:]
        expect = base_aim_action(newest, env.core)
        got = obs_proportional(env)
        self.assertLess(float((expect[:, :2] - got[:, :2]).abs().max()), 1e-6)

    def test_residual_aim_adds_the_base_law(self):
        env = AutoAimVecEnv(num_envs=8, device="cpu", dr=CLEAN, seed=7, obs_history=1,
                            residual_aim=True)
        env.reset()
        base = obs_proportional(env)
        zeros = torch.zeros(8, 3)
        zeros[:, 2] = -1.0
        before = env.core.yaw.clone()
        env.step(zeros)
        after = env.core.yaw.clone()
        moved = bool((after - before).abs().max() > 1e-4)
        self.assertTrue(moved or float(base[:, 0].abs().max()) < 1e-6,
                        "a zero residual must still apply the analytic base law")


if __name__ == "__main__":
    unittest.main()
