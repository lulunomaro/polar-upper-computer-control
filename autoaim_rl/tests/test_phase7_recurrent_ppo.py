"""TASK 14 (part 1): recurrent actor-critic + PPO, checked without Isaac Lab.

The important invariants beyond "it runs": the actor must be *blind* to the privileged group
(goal §5 -- otherwise the deployed network silently depends on simulator truth), the GAE must match
a hand computation, and the loop must actually learn on a toy task (a sign error in GAE or the
value target still "runs" but never improves).
"""

from __future__ import annotations

import math
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from policies.networks import NetworkCfg, RecurrentActorCritic  # noqa: E402
from policies.ppo import PpoCfg, RecurrentPPO, RolloutBuffer  # noqa: E402


class NetworkTests(unittest.TestCase):
    def setUp(self):
        torch.manual_seed(0)
        self.cfg = NetworkCfg(obs_dim=21, critic_obs_dim=33, gru_hidden=32,
                              feature_mlp=(64, 64), critic_mlp=(64, 32), head_hidden=(16,))
        self.policy = RecurrentActorCritic(self.cfg)

    def test_shapes_and_hidden_propagation(self):
        obs = torch.randn(5, 21)
        cobs = torch.randn(5, 33)
        hidden = self.policy.initial_hidden(5)
        mean, logit, value, new_hidden = self.policy(obs, cobs, hidden)
        self.assertEqual(tuple(mean.shape), (5, 3))
        self.assertEqual(tuple(logit.shape), (5,))
        self.assertEqual(tuple(value.shape), (5,))
        self.assertEqual(tuple(new_hidden[0].shape), (1, 5, 32))
        self.assertFalse(torch.allclose(hidden[0], new_hidden[0]))

    def test_actor_is_blind_to_the_privileged_observation(self):
        """Goal §5: the privileged vector may only influence the critic."""

        obs = torch.randn(4, 21)
        cobs_a = torch.randn(4, 33)
        cobs_b = cobs_a + 10.0                      # wildly different privileged information
        hidden = self.policy.initial_hidden(4)
        mean_a, logit_a, value_a, _ = self.policy(obs, cobs_a, hidden)
        mean_b, logit_b, value_b, _ = self.policy(obs, cobs_b, hidden)
        self.assertTrue(torch.allclose(mean_a, mean_b))
        self.assertTrue(torch.allclose(logit_a, logit_b))
        self.assertFalse(torch.allclose(value_a, value_b))     # the critic does see it

    def test_action_and_log_prob_are_consistent(self):
        obs, cobs = torch.randn(3, 21), torch.randn(3, 33)
        action, log_prob, value, _ = self.policy.act(obs, cobs)
        self.assertEqual(tuple(action.shape), (3, 4))
        self.assertTrue(torch.isfinite(log_prob).all())
        self.assertTrue(((action[:, 3] == 0) | (action[:, 3] == 1)).all())   # trigger is binary
        mean, logit, _, _ = self.policy(obs, cobs)
        dist = self.policy.distribution(mean, logit)
        manual = dist.log_prob(action)
        self.assertTrue(torch.allclose(manual, log_prob, atol=1e-6))

    def test_fixed_action_log_prob_matches_the_gaussian_formula(self):
        mean = torch.zeros(1, 3)
        std = torch.full((1, 3), 0.5)
        dist = self.policy.distribution(mean, torch.zeros(1), std=std)
        action = torch.tensor([[0.5, 0.0, -0.5, 1.0]])
        expected_gauss = sum(-0.5 * ((a / 0.5) ** 2 + math.log(2 * math.pi * 0.25))
                             for a in (0.5, 0.0, -0.5))
        expected = expected_gauss + math.log(0.5)          # p(trigger=1) = 0.5
        self.assertAlmostEqual(float(dist.log_prob(action)), expected, places=5)

    def test_mask_zero_resets_the_memory(self):
        obs = torch.randn(2, 21)
        cobs = torch.randn(2, 33)
        # start from a *non-zero* memory, otherwise masking a zero hidden proves nothing
        _, _, _, memory = self.policy(obs, cobs, self.policy.initial_hidden(2))
        _, _, _, moved = self.policy(obs, cobs, memory)
        _, _, _, reset = self.policy(obs, cobs, memory, masks=torch.zeros(2))
        _, _, _, fresh = self.policy(obs, cobs, self.policy.initial_hidden(2))
        self.assertTrue(torch.allclose(reset[0], fresh[0]))
        self.assertFalse(torch.allclose(moved[0], reset[0]))


class GaeTests(unittest.TestCase):
    def test_gae_matches_a_hand_computed_two_step_case(self):
        buf = RolloutBuffer(2, 1, 3, 3, 4, "cpu")
        buf.rewards[0, 0] = 1.0
        buf.rewards[1, 0] = 2.0
        buf.values[0, 0] = 0.5
        buf.values[1, 0] = 1.0
        buf.dones[0, 0] = 0.0
        buf.dones[1, 0] = 1.0
        gamma, lam = 0.9, 0.8
        adv = buf.compute_gae(torch.tensor([0.0]), gamma, lam)
        # t=1: terminal -> delta = 2.0 - 1.0 = 1.0 (no bootstrap), gae = 1.0
        self.assertAlmostEqual(float(adv[1, 0]), 1.0, places=6)
        # t=0: delta = 1.0 + 0.9*1.0 - 0.5 = 1.4 ; gae = 1.4 + 0.9*0.8*1.0 = 2.12
        self.assertAlmostEqual(float(adv[0, 0]), 2.12, places=6)


class _ReachEnv:
    """Toy task: push a scalar position toward a target.  3-D observation, 4-D privileged."""

    num_envs = 64
    obs_dim = 3
    critic_obs_dim = 4

    def __init__(self, seed: int = 0) -> None:
        self.rng = np.random.default_rng(seed)
        self.pos = np.zeros(self.num_envs)
        self.target = np.zeros(self.num_envs)
        self.returns = np.zeros(self.num_envs)
        self.recent_returns = []

    def _obs(self):
        obs = np.stack([self.pos, self.target, self.target - self.pos], axis=-1).astype(np.float32)
        cobs = np.concatenate([obs, np.zeros((self.num_envs, 1), np.float32)], axis=-1)
        return obs, cobs

    def reset(self):
        self.pos = self.rng.uniform(-1.0, 1.0, self.num_envs).astype(np.float32)
        self.target = self.rng.uniform(-1.0, 1.0, self.num_envs).astype(np.float32)
        self.returns[:] = 0.0
        return self._obs()

    def step(self, actions):
        actions = np.asarray(actions)
        self.pos = np.clip(self.pos + np.tanh(actions[:, 0]) * 0.1, -2.0, 2.0)
        reward = -np.abs(self.pos - self.target)
        self.returns += reward
        terminated = np.zeros(self.num_envs, dtype=bool)
        truncated = np.zeros(self.num_envs, dtype=bool)
        info = {"mean_return": float(self.returns.mean())}
        return (*self._obs(), reward.astype(np.float32), terminated, truncated, info)


class TrainerTests(unittest.TestCase):
    def _trainer(self, seed=0):
        torch.manual_seed(seed)
        cfg = NetworkCfg(obs_dim=3, critic_obs_dim=4, gru_hidden=32, feature_mlp=(64, 64),
                         critic_mlp=(64, 64), head_hidden=(32,), init_noise_std=0.5)
        policy = RecurrentActorCritic(cfg)
        ppo = RecurrentPPO(policy, PpoCfg(rollout_length=16, epochs=4, num_mini_batches=4,
                                          learning_rate=3e-3, entropy_coef=0.0), device="cpu")
        return ppo

    def test_ppo_improves_a_toy_task(self):
        env = _ReachEnv(seed=1)
        ppo = self._trainer()
        ppo.train(env, iterations=1)
        first = np.mean([h["mean_reward"] for h in ppo.history[:1]])
        ppo.train(env, iterations=40)
        last = np.mean([h["mean_reward"] for h in ppo.history[-10:]])
        self.assertGreater(last, first + 0.15, f"first={first:.4f} last={last:.4f}")
        for h in ppo.history:
            self.assertTrue(math.isfinite(h["policy_loss"]) and math.isfinite(h["value_loss"]))

    def test_save_and_load_round_trip(self):
        env = _ReachEnv(seed=2)
        ppo = self._trainer()
        ppo.train(env, iterations=2)
        obs = torch.randn(4, 3)
        cobs = torch.randn(4, 4)
        before = ppo.policy(obs, cobs)[0].detach().clone()
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "actor.pt"
            ppo.save(path)
            fresh = self._trainer(seed=99)
            fresh.load(path)
            after = fresh.policy(obs, cobs)[0].detach()
        self.assertTrue(torch.allclose(before, after, atol=1e-6))

    def test_config_validation(self):
        with self.assertRaises(ValueError):
            NetworkCfg(obs_dim=0).validate()
        with self.assertRaises(ValueError):
            NetworkCfg(min_noise_std=0.5, init_noise_std=0.1).validate()


if __name__ == "__main__":
    unittest.main()
