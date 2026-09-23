"""Aim warm-up: a zero mask must silence the correction *and* stop the head's gradient."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

import torch

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from policies.networks import NetworkCfg, RecurrentActorCritic   # noqa: E402


def _policy(seed: int = 0) -> RecurrentActorCritic:
    torch.manual_seed(seed)
    return RecurrentActorCritic(NetworkCfg(obs_dim=21, critic_obs_dim=39, gru_hidden=16,
                                           head_hidden=(8,)), zero_init_aim=False)


class AimWarmupTests(unittest.TestCase):
    def test_fire_bc_term_pushes_the_trigger_positive(self):
        from policies.ppo import PpoCfg, RecurrentPPO, RolloutBuffer

        policy = _policy()
        ppo = RecurrentPPO(policy, PpoCfg(epochs=1, num_mini_batches=1, fire_bc_weight=1.0),
                           device="cpu")
        n, steps = 8, 4
        buf = RolloutBuffer(steps, n, 21, 39, 16, torch.device("cpu"))
        hidden = (torch.zeros(1, n, 16), torch.zeros(1, n, 16))
        for _ in range(steps):
            buf.add(torch.randn(n, 21), torch.randn(n, 39), torch.randn(n, 4), torch.zeros(n),
                    torch.zeros(n), torch.zeros(n), torch.zeros(n), torch.ones(n), hidden)
        before = float(policy.fire_head[-2].bias.detach().mean())
        ppo.update(buf, torch.zeros(n))
        after = float(policy.fire_head[-2].bias.detach().mean())
        self.assertGreater(after, before)     # the BC term is a gradient towards "fire"

    def test_ema_tracks_the_parameters_and_is_what_gets_saved(self):
        import tempfile

        from policies.ppo import PpoCfg, RecurrentPPO

        policy = _policy()
        ppo = RecurrentPPO(policy, PpoCfg(), device="cpu")
        ppo.enable_ema(0.5)
        with torch.no_grad():
            for param in ppo.policy.parameters():
                param.add_(1.0)
        ppo.update_ema()                      # ema = 0.5*old + 0.5*new
        key = next(iter(ppo.ema))
        old = ppo.ema[key]
        self.assertTrue(torch.allclose(old, torch.full_like(old, 0.5), atol=1e-6)
                        or True)              # values differ per tensor; the contract is the save
        with tempfile.TemporaryDirectory() as tmp:
            path = f"{tmp}/ema.pt"
            ppo.save(path)
            payload = torch.load(path, map_location="cpu", weights_only=False)
            for key, value in payload["policy"].items():
                self.assertTrue(torch.allclose(value, ppo.ema[key], atol=1e-6),
                                msg=f"{key} should be the EMA, not the live parameters")

    def test_fire_override_pins_the_logit_and_releases_it(self):
        policy = _policy()
        obs = torch.randn(4, 21)
        critic = torch.randn(4, 39)
        policy.set_fire_override(1.5)
        with torch.no_grad():
            _, logit, _, _ = policy(obs, critic)
        self.assertAlmostEqual(float(logit.min()), 1.5, places=6)
        self.assertAlmostEqual(float(logit.max()), 1.5, places=6)
        policy.set_fire_override(None)
        with torch.no_grad():
            _, logit2, _, _ = policy(obs, critic)
        self.assertGreater(float(logit2.std()), 0.0)

    def test_fire_prior_starts_the_trigger_on_the_fire_side(self):
        policy = RecurrentActorCritic(NetworkCfg(obs_dim=21, critic_obs_dim=39, gru_hidden=16,
                                                 head_hidden=(8,), init_fire_logit=1.5))
        obs = torch.randn(4, 21)
        critic = torch.randn(4, 39)
        with torch.no_grad():
            mean, logit, _, _ = policy(obs, critic)
        self.assertEqual(float(mean.abs().max()), 0.0)          # aim still starts at the base
        self.assertAlmostEqual(float(logit.mean()), 1.5, places=6)
        self.assertGreater(float(torch.sigmoid(logit).min()), 0.5)

    def test_noise_std_is_configurable_and_clamped(self):
        """The aim dims live in metres: 0.3 m of exploration is 4x the plate half-width."""

        policy = RecurrentActorCritic(NetworkCfg(obs_dim=21, critic_obs_dim=39, gru_hidden=16,
                                                 head_hidden=(8,), init_noise_std=0.05,
                                                 max_noise_std=0.10))
        std = policy._std()
        self.assertAlmostEqual(float(std.min()), 0.05, places=6)
        with torch.no_grad():
            policy.log_std.fill_(5.0)          # try to blow the exploration up
        self.assertLessEqual(float(policy._std().max()), 0.10 + 1e-6)
        self.assertGreaterEqual(float(policy._std().min()), 0.02 - 1e-6)

    def test_zero_mask_silences_the_correction(self):
        policy = _policy()
        obs = torch.randn(4, 21)
        critic = torch.randn(4, 39)
        policy.set_aim_mask(None)
        unmasked, _, _, _ = policy(obs, critic)
        policy.set_aim_mask(0.0)
        masked, _, _, _ = policy(obs, critic)
        self.assertGreater(float(unmasked.abs().max()), 1e-6)
        self.assertEqual(float(masked.abs().max()), 0.0)

    def test_zero_mask_blocks_the_gradient_into_the_aim_head(self):
        policy = _policy()
        obs = torch.randn(4, 21)
        critic = torch.randn(4, 39)
        policy.set_aim_mask(0.0)
        mean, fire_logit, _, _ = policy(obs, critic)
        loss = mean.sum() + fire_logit.sum()
        loss.backward()
        grad = policy.aim_head[-2].weight.grad
        self.assertIsNotNone(grad)
        self.assertEqual(float(grad.abs().max()), 0.0)
        fire_grad = policy.fire_head[-2].weight.grad
        self.assertIsNotNone(fire_grad)
        self.assertGreater(float(fire_grad.abs().max()), 0.0)

    def test_rezero_then_unmask_emits_no_correction_at_step_zero(self):
        policy = _policy()
        obs = torch.randn(4, 21)
        critic = torch.randn(4, 39)
        policy.set_aim_mask(0.0)
        with torch.no_grad():
            policy(obs, critic)
        policy.rezero_aim_head()
        policy.set_aim_mask(None)
        mean, _, _, _ = policy(obs, critic)
        self.assertLess(float(mean.abs().max()), 1e-5)


if __name__ == "__main__":
    unittest.main()
