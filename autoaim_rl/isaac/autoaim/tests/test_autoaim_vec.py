"""Deterministic tests for the batched auto-aim core (torch, CPU, no Isaac)."""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from autoaim_core import AutoAimConfig  # noqa: E402
from autoaim_vec import DrCfg, VecAutoAimCore  # noqa: E402

CLEAN = DrCfg(enabled=False)


def _static_cfg(**kw) -> AutoAimConfig:
    base = dict(
        spin_speed_min_rad_s=0.0,
        spin_speed_max_rad_s=0.0,
        spin_modulation_hz=0.0,
        spin_flip_prob_per_s=0.0,
        spin_slew_per_s=1.0e6,
        perception_pos_sigma_m=0.0,
        perception_angle_sigma_rad=0.0,
        perception_dropout_p=0.0,
        perception_latency_s=0.0,
    )
    base.update(kw)
    return AutoAimConfig(**base)


def _point_at(core: VecAutoAimCore, aim: torch.Tensor) -> None:
    """Snap the bore onto ``aim`` (bypasses the rate limits; control is not under test here)."""

    # The muzzle sits 0.12 m down the bore, so the bore that points at ``aim`` from the *new*
    # muzzle is a fixed point -- two refinement passes are enough (0.12 m / 5 m ~ 1.4 deg).
    for _ in range(2):
        d = aim - core._muzzle()
        core.yaw = torch.atan2(d[:, 1], d[:, 0])
        core.pitch = torch.atan2(d[:, 2], d[:, :2].norm(dim=-1))
    core.yaw_rate = torch.zeros_like(core.yaw)
    core.pitch_rate = torch.zeros_like(core.pitch)


def _fire_once(core: VecAutoAimCore, aim: torch.Tensor, steps: int = 60) -> dict:
    _point_at(core, aim)
    fire = torch.zeros(core.num_envs, core.action_dim, device=core.device)
    fire[:, 2] = 1.0
    out = core.step(fire)
    noop = torch.zeros_like(fire)
    noop[:, 2] = -1.0
    for _ in range(steps):
        out = core.step(noop)
    return out.info


class BallisticHitTests(unittest.TestCase):
    def test_static_target_exact_shot_hits(self):
        core = VecAutoAimCore(8, config=_static_cfg(armor_count=4), device="cpu", seed=7, dr=CLEAN)
        core.reset()
        aim, _ = core.intercept_point()
        info = _fire_once(core, aim, steps=80)
        self.assertGreaterEqual(float(info["hits"].min()), 1.0, f"hits={info['hits'].tolist()}")
        self.assertEqual(float(info["misses"].max()), 0.0)

    def test_misaligned_shot_misses(self):
        core = VecAutoAimCore(8, config=_static_cfg(), device="cpu", seed=11, dr=CLEAN)
        core.reset()
        aim, _ = core.intercept_point()
        d = aim - core._muzzle()
        a = math.radians(30.0)
        rot = torch.tensor([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0], [0.0, 0.0, 1.0]])
        info = _fire_once(core, torch.einsum("ij,nj->ni", rot, d) + core._muzzle(), steps=80)
        self.assertEqual(float(info["hits"].max()), 0.0)
        self.assertGreaterEqual(float(info["misses"].min()), 1.0)


class ContractTests(unittest.TestCase):
    def test_observation_contract_and_reset(self):
        core = VecAutoAimCore(4, device="cpu", seed=3, dr=CLEAN)
        out = core.step(torch.zeros(4, 3))
        self.assertEqual(tuple(out.obs.shape), (4, core.obs_dim))
        self.assertEqual(core.obs_dim, 7 + core.plate_feature_dim * core.n_armor + 3)
        self.assertTrue(bool(torch.isfinite(out.obs).all()))
        self.assertEqual(tuple(out.reward.shape), (4,))
        self.assertEqual(out.terminated.dtype, torch.bool)
        core.reset(torch.tensor([1, 3]))
        self.assertEqual(float(core.t[1]), 0.0)
        self.assertEqual(float(core.t[3]), 0.0)
        self.assertNotEqual(float(core.t[0]), 0.0)
        self.assertTrue(bool(torch.isfinite(core.obs).all()))

    def test_invisible_plate_features_are_masked(self):
        core = VecAutoAimCore(2, device="cpu", seed=5, dr=CLEAN)
        core.reset()
        fresh = core._measure()
        feats = core._plate_features(fresh).reshape(core.num_envs, core.n_armor,
                                                    core.plate_feature_dim)
        hidden = fresh[..., 6] < 0.5
        self.assertGreater(int(hidden.sum()), 0, "no hidden plate in this seed")
        self.assertEqual(float(feats[..., 0][hidden].abs().max()), 0.0)
        self.assertEqual(float(feats[..., 1:][hidden].abs().max()), 0.0)

    def test_episode_truncates_at_configured_length(self):
        core = VecAutoAimCore(2, config=_static_cfg(), device="cpu", seed=2, episode_seconds=0.05,
                              dr=CLEAN)
        noop = torch.zeros(2, 3)
        noop[:, 2] = -1.0
        out = None
        for _ in range(core.max_episode_steps):
            out = core.step(noop)
        self.assertTrue(bool(out.truncated.all()))


class LeadFeatureTests(unittest.TestCase):
    """The observation must hand the policy a *ballistic* lead, not just where the plate is now.

    Same controller, same episodes: one aims at the lead features (indices 8/9), the other at the
    raw azimuth/elevation (1/2).  This is the unit-test twin of the teacher benchmark
    (`bench_teacher.py`: 34.0% hits with the rotation-model lead vs 15.5% with a constant-velocity
    one), and it is deliberately a *relative* assertion -- absolute hit rates on a fixed seed are
    too noisy to pin down.
    """

    @staticmethod
    def _rollout(core: VecAutoAimCore, mode: str, steps: int = 400) -> float:
        core.reset()
        dim = core.plate_feature_dim
        for _ in range(steps):
            obs = core.obs
            feats = obs[:, 7:7 + dim * core.n_armor].reshape(-1, core.n_armor, dim)
            vis = feats[..., 0] > 0.5
            az, el = (feats[..., 8], feats[..., 9]) if mode == "lead" else (feats[..., 1], feats[..., 2])
            cost = torch.where(vis, az.abs() + el.abs(), torch.full_like(az, 1e6))
            best = cost.argmin(dim=-1)[:, None]
            a_az = az.gather(1, best).squeeze(1)
            a_el = el.gather(1, best).squeeze(1)
            none = ~vis.any(dim=-1)
            a_az = torch.where(none, torch.zeros_like(a_az), a_az)
            a_el = torch.where(none, torch.zeros_like(a_el), a_el)
            fire = (a_az.abs() < 0.02) & (a_el.abs() < 0.02)
            core.step(torch.stack((a_az * 8.0, a_el * 8.0, torch.where(fire, 1.0, -1.0)), dim=-1))
        return float(core.hits.sum() / core.shots.sum().clamp_min(1.0))

    def test_lead_feature_is_exact_for_a_static_plate(self):
        """With a static plate the lead degenerates to "current direction + gravity drop".

        That makes it checkable exactly: the azimuth must match, and the elevation must be raised by
        atan(drop(flight_time) / range).  (The *rotation* half of the lead is validated by
        ``bench_teacher.py``: constant-velocity lead 15.5% hits vs rotation-model lead 36.2%.)
        """

        cfg = _static_cfg()                      # spin speed 0: the plate does not move
        core = VecAutoAimCore(4, config=cfg, device="cpu", seed=17, dr=CLEAN)
        core.reset()
        for _ in range(5):
            core.step(torch.zeros(core.num_envs, core.action_dim))
        dim = core.plate_feature_dim
        feats = core.obs[:, 7:7 + dim * core.n_armor].reshape(-1, core.n_armor, dim)
        vis = feats[..., 0] > 0.5
        self.assertGreater(int(vis.sum()), 0, "no visible plate to check")
        az_err = float(torch.rad2deg((feats[..., 8] - feats[..., 1]).abs()[vis]).mean())
        el_gain = float(torch.rad2deg((feats[..., 9] - feats[..., 2])[vis]).mean())
        ranges = (feats[..., 3][vis] * 10.0)
        flight = ranges / cfg.bullet_speed_mps
        expected = float(torch.rad2deg(torch.atan((0.5 * 9.81 * flight ** 2) / ranges)).mean())
        self.assertLess(az_err, 0.3, f"static lead azimuth off by {az_err:.2f} deg")
        self.assertGreater(el_gain, 0.0, "lead does not compensate the drop")
        self.assertLess(abs(el_gain - expected) / expected, 0.25,
                        f"drop compensation {el_gain:.2f} deg vs expected {expected:.2f} deg")

    def test_lead_controller_scores_hits(self):
        # Rate limits matter here: the reference AutoAimConfig allows 10 rad/s, which no gimbal in
        # the log can do (measured 1.6-2.8 rad/s), and with a 10 rad/s axis both controllers just
        # oscillate.  The strong ablation (34.0% vs 15.5% hits) lives in bench_teacher.py; this is
        # the unit-level floor.
        cfg = _static_cfg(spin_speed_min_rad_s=8.0, spin_speed_max_rad_s=8.0, spin_modulation_hz=0.0,
                          yaw_rate_max_rad_s=2.5, pitch_rate_max_rad_s=2.0)
        lead = VecAutoAimCore(256, config=cfg, device="cpu", seed=17, dr=CLEAN)
        raw = VecAutoAimCore(256, config=cfg, device="cpu", seed=17, dr=CLEAN)
        lead_rate = self._rollout(lead, "lead")
        raw_rate = self._rollout(raw, "raw")
        self.assertGreaterEqual(lead_rate, raw_rate * 0.9,
                                f"lead {lead_rate:.3f} vs raw {raw_rate:.3f}")
        self.assertGreater(lead_rate, 0.05, f"lead-feature hit rate too low: {lead_rate:.3f}")


if __name__ == "__main__":
    unittest.main()
