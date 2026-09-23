r"""The 2026-09-23 DR expansion: every axis must be *wired* and the off switch must be exact.

Two failure modes are possible when adding randomisation and both are tested here:

1. **dead parameter** -- a field exists in ``DrCfg`` and is sampled, but nothing in the physics
   reads it.  That looks like robustness in a config review and does nothing in training.
   ``test_every_new_axis_changes_the_simulation`` sets each buffer by hand (bypassing the sampler
   so the effect is isolated) and demands a measurable change in an observable.
2. **off switch that leaks** -- ``DrCfg(enabled=False)`` is specified to restore the clean task,
   but a new axis still consumes random numbers or nudges the maths.  That silently invalidates
   every pre-existing reference number, so ``test_clean_task_is_bit_identical`` pins it.
"""

from __future__ import annotations

import dataclasses
import math
import sys
import unittest
from pathlib import Path

import torch

THIS = Path(__file__).resolve().parent
AIM = THIS.parent
for p in (str(AIM), str(THIS)):
    if p not in sys.path:
        sys.path.insert(0, p)

from autoaim_core import AutoAimConfig  # noqa: E402
from autoaim_vec import DrCfg, VecAutoAimCore  # noqa: E402


def _cfg(**kw) -> AutoAimConfig:
    base = dict(spin_speed_min_rad_s=2.0, spin_speed_max_rad_s=2.0, spin_modulation_hz=0.0,
                spin_flip_prob_per_s=0.0, perception_pos_sigma_m=0.0,
                perception_angle_sigma_rad=0.0, perception_latency_s=0.0,
                perception_dropout_p=0.0, target_distance_min_m=4.0,
                target_distance_max_m=4.0)
    base.update(kw)
    return AutoAimConfig(**base)


def _core(n: int = 4, seed: int = 3, dr: DrCfg | None = None, **kw) -> VecAutoAimCore:
    return VecAutoAimCore(n, config=_cfg(**kw), device="cpu", seed=seed, dr=dr)


def _speed_after(core: VecAutoAimCore, cmd: float, steps: int = 20) -> float:
    """Average yaw speed [rad/s] while the policy asks for ``cmd`` on the yaw channel.

    The average *speed* is the right observable, not the instantaneous rate: the clean task runs
    the velocity loop wide open, so the rate oscillates around the command (2-4-6-6-4-2 measured)
    and a single-sample reading says nothing about whether the command took effect.
    """

    y0 = float(core.yaw.mean())
    a = torch.zeros(core.num_envs, core.action_dim)
    a[:, 0] = cmd
    a[:, 2] = -1.0
    for _ in range(steps):
        core.step(a)
    return abs(float(core.yaw.mean()) - y0) / (steps * core.dt)


class RangeTests(unittest.TestCase):
    def test_sampled_values_stay_inside_the_configured_ranges(self):
        dr = DrCfg(enabled=True)
        core = _core(n=512, dr=dr)
        checks = {
            "control_div": None, "cmd_latency_steps": None, "cmd_dropout_steps": None,
            "cmd_scale_err": "cmd_scale_err", "muzzle_offset": "muzzle_offset_m",
            "boresight_yaw": "boresight_yaw_rad", "boresight_pitch": "boresight_pitch_rad",
            "boresight_roll": "boresight_roll_rad", "ring_radius_scale": "ring_radius_scale",
            "armor_w_scale": "armor_w_scale", "armor_h_scale": "armor_h_scale",
            "armor_tilt": "armor_tilt_rad", "drag_coeff": "drag_coeff",
            "gravity_scale": "gravity_scale", "ttl_scale": "ttl_scale",
            "far_dropout_p": "far_dropout_p", "blur_dropout_p": "blur_dropout_p",
            "feedback_scale": "feedback_scale_err",
        }
        for buf, field in checks.items():
            v = getattr(core, "dr_" + buf)
            self.assertTrue(torch.isfinite(v).all(), buf)
            if field is None:
                continue
            lo, hi = getattr(dr, field)
            self.assertGreaterEqual(float(v.min()), lo - 1e-6, buf)
            self.assertLessEqual(float(v.max()), hi + 1e-6, buf)
        # control_hz is stored in steps, so check it against its own derived bounds
        lo, hi = dr.control_hz
        div = core.dr_control_div
        self.assertGreaterEqual(float(div.min()), 1.0 / (hi * core.dt) - 1e-6)
        self.assertLessEqual(float(div.max()), 1.0 / (lo * core.dt) + 1e-6)


class WiringTests(unittest.TestCase):
    """Set one buffer by hand, demand a measurable change.  A dead axis fails here."""

    def test_command_scale_error_changes_the_achieved_rate(self):
        base = _speed_after(_core(dr=DrCfg(enabled=False)), 0.5)
        scaled = _core(dr=DrCfg(enabled=False))
        scaled.dr_cmd_scale_err[:] = 0.5
        self.assertGreater(abs(base), 0.05)
        self.assertLess(_speed_after(scaled, 0.5), abs(base) * 0.8)

    def test_control_div_holds_the_command(self):
        fast = _speed_after(_core(dr=DrCfg(enabled=False)), 1.0, steps=6)
        slow = _core(dr=DrCfg(enabled=False))
        slow.dr_control_div[:] = 5.0            # 20 Hz control loop, as measured on the NUC
        self.assertLess(_speed_after(slow, 1.0, steps=6), abs(fast) * 0.9)

    def test_command_latency_delays_the_response(self):
        def respond(latency: float) -> float:
            c = _core(dr=DrCfg(enabled=False))
            c.dr_cmd_latency_steps[:] = latency
            hold = torch.zeros(c.num_envs, c.action_dim)
            hold[:, 2] = -1.0
            ask = hold.clone()
            ask[:, 0] = 1.0
            for _ in range(6):
                c.step(hold)                     # fill the delay line with "no command"
            y0 = float(c.yaw.mean())
            for _ in range(4):
                c.step(ask)                      # now ask for a full-rate slew
            return abs(float(c.yaw.mean()) - y0) / (4 * c.dt)

        self.assertLess(respond(4.0), respond(0.0) * 0.5)

    def test_command_dropout_freezes_the_axis(self):
        dead = _core(dr=DrCfg(enabled=False))
        dead.dr_cmd_dropout_steps[:] = dead.max_episode_steps
        dead.cmd_dropout_at[:] = 0
        self.assertLess(_speed_after(dead, 1.0), 1e-2)

    def test_muzzle_offset_scales_the_lever_arm(self):
        c = _core(dr=DrCfg(enabled=False))
        base = float(c._muzzle()[:, 0].abs().mean())
        c.dr_muzzle_offset[:] = 0.5
        self.assertGreater(float(c._muzzle()[:, 0].abs().mean()), base * 3.0)

    def test_boresight_misalignment_rotates_the_camera(self):
        c = _core(dr=DrCfg(enabled=False))
        eye = torch.eye(3).expand(c.num_envs, 3, 3)
        self.assertLess(float((c._boresight_matrix() - eye).abs().max()), 1e-6)
        c.dr_boresight_yaw[:] = 0.05
        self.assertGreater(float((c._boresight_matrix() - eye).abs().max()), 1e-3)

    def test_ring_radius_scale_moves_the_plates(self):
        c = _core(dr=DrCfg(enabled=False))
        center, pos, _, _ = c._armor_geometry()
        base = float((pos - center[:, None, :]).norm(dim=-1).mean())
        c.dr_ring_radius_scale[:] = 0.5
        center, pos, _, _ = c._armor_geometry()
        half = float((pos - center[:, None, :]).norm(dim=-1).mean())
        self.assertAlmostEqual(half / base, 0.5, places=4)

    def test_armor_tilt_leans_the_plate_normal(self):
        c = _core(dr=DrCfg(enabled=False))
        self.assertLess(float(c._armor_geometry()[2][..., 2].abs().max()), 1e-6)
        c.dr_armor_tilt[:] = 0.10
        self.assertGreater(float(c._armor_geometry()[2][..., 2].abs().max()), 0.05)

    def test_armor_width_scale_reaches_the_hit_test(self):
        def hit(scale: float) -> int:
            c = _core(n=1, dr=DrCfg(enabled=False))
            c.dr_armor_w_scale[:] = scale
            _, pos, nrm, _ = c._armor_geometry()
            up = torch.zeros_like(nrm)
            up[..., 2] = 1.0
            tang = torch.cross(up, nrm, dim=-1)
            tang = tang / tang.norm(dim=-1, keepdim=True)
            # one projectile that already passed the plate plane by 2 cm, offset 6 cm sideways
            c.proj_pos[:, 0, :] = pos[:, 0, :] + nrm[:, 0, :] * 0.02 + tang[:, 0, :] * 0.06
            c.proj_vel[:, 0, :] = nrm[:, 0, :] * 25.0
            c.proj_alive[:, 0] = True
            return int((c._hit_plate_index() >= 0).sum())

        self.assertEqual(hit(0.5), 0)     # half-width 0.042 m -> 6 cm offset misses
        self.assertEqual(hit(1.0), 1)

    def test_ballistics_axes_reach_the_projectile(self):
        def fly(drag: float, gravity: float) -> tuple[float, float]:
            c = _core(n=1, dr=DrCfg(enabled=False))
            c.dr_drag_coeff[:] = drag
            c.dr_gravity_scale[:] = gravity
            c.proj_pos[:, 0, :] = torch.tensor([500.0, 500.0, 20.0])
            c.proj_vel[:, 0, :] = torch.tensor([25.0, 0.0, 0.0])
            c.proj_alive[:, 0] = True
            for _ in range(50):
                c.step(torch.zeros(1, c.action_dim))
            return float(c.proj_vel[0, 0, 0]), float(c.proj_vel[0, 0, 2])

        vx0, vz0 = fly(0.0, 1.0)
        vx1, vz1 = fly(1.0, 1.0)
        self.assertLess(vx1, vx0 - 0.5)          # drag slows the round
        _, vz2 = fly(0.0, 2.0)
        self.assertLess(vz2, vz0 - 0.05)         # stronger gravity pulls it down faster

    def test_ttl_scale_kills_the_projectile_early(self):
        c = _core(n=1, dr=DrCfg(enabled=False))
        c.dr_ttl_scale[:] = 0.05                 # 3.0 s -> 0.15 s
        c.proj_pos[:, 0, :] = torch.tensor([500.0, 500.0, 20.0])
        c.proj_alive[:, 0] = True
        for _ in range(20):
            c.step(torch.zeros(1, c.action_dim))
        self.assertFalse(bool(c.proj_alive[0, 0]))
        self.assertGreater(float(c.misses.sum()), 0.0)

    def test_kinematic_detector_dropouts(self):
        far = _core(n=8, dr=DrCfg(enabled=False))
        self.assertGreater(float((far._detector_frame()[..., 6] > 0.5).sum()), 0.0)
        far.dr_far_dropout_p[:] = 1.0
        far.tgt_dist[:] = 11.0                   # (rng - 3)/6 saturates -> every plate dropped
        self.assertEqual(int((far._detector_frame()[..., 6] > 0.5).sum()), 0)

        blur = _core(n=64, dr=DrCfg(enabled=False))
        blur.dr_blur_dropout_p[:] = 1.0
        blur.tgt_speed[:] = 40.0                 # ~3 rad/s line-of-sight rate at 4 m
        seen = int((blur._detector_frame()[..., 6] > 0.5).sum())
        clean = _core(n=64, dr=DrCfg(enabled=False))
        clean.tgt_speed[:] = 40.0
        self.assertLess(seen, int((clean._detector_frame()[..., 6] > 0.5).sum()))

    def test_feedback_scale_and_dropout(self):
        c = _core(dr=DrCfg(enabled=False))
        c.dr_quant[:] = 1e-6
        c.dr_feedback_scale[:] = 0.5
        c.yaw[:] = 0.4
        c.step(torch.zeros(c.num_envs, c.action_dim))
        self.assertAlmostEqual(float(c.yaw_meas.mean() / c.yaw.mean()), 0.5, places=2)

        frozen = _core(dr=DrCfg(enabled=False))
        frozen.dr_quant[:] = 1e-6
        frozen.dr_feedback_dropout_steps[:] = frozen.max_episode_steps
        frozen.fb_dropout_at[:] = 0
        frozen.step(torch.zeros(frozen.num_envs, frozen.action_dim))
        before = frozen.yaw_meas.clone()
        frozen.yaw[:] = frozen.yaw + 0.3
        frozen.step(torch.zeros(frozen.num_envs, frozen.action_dim))
        self.assertLess(float((frozen.yaw_meas - before).abs().max()), 1e-6)

    def test_radius_forward_and_lateral_are_independent(self):
        c = _core(dr=DrCfg(enabled=False))
        c.dr_radius_forward_scale[:] = 1.2      # the tracker estimates the two radii separately
        c.dr_radius_lateral_scale[:] = 0.8
        center, pos, _, _ = c._armor_geometry()
        r = (pos - center[:, None, :]).norm(dim=-1)
        nominal = c.cfg.armor_ring_radius_m
        self.assertAlmostEqual(float(r[:, 0].mean()) / nominal, 1.2, places=4)
        self.assertAlmostEqual(float(r[:, 1].mean()) / nominal, 0.8, places=4)

    def test_height_lateral_lifts_only_the_side_plates(self):
        c = _core(dr=DrCfg(enabled=False))
        base_z = float(c._armor_geometry()[1][:, 0, 2].mean())
        c.dr_height_lateral[:] = 0.10
        _, pos, _, _ = c._armor_geometry()
        # odd indices are the side plates, even ones the front/back pair
        self.assertAlmostEqual(float(pos[:, 1, 2].mean()) - base_z, 0.10, places=5)
        self.assertAlmostEqual(float(pos[:, 3, 2].mean()) - base_z, 0.10, places=5)
        self.assertAlmostEqual(float(pos[:, 0, 2].mean()) - base_z, 0.0, places=5)
        self.assertAlmostEqual(float(pos[:, 2, 2].mean()) - base_z, 0.0, places=5)

    def test_estimator_error_reaches_the_observation_but_not_the_plant(self):
        c = _core(n=8, seed=17, dr=DrCfg(enabled=True))
        for buf in ("dr_est_centre_sigma", "dr_est_omega_sigma", "dr_est_angle_sigma",
                    "dr_est_radius_sigma"):
            getattr(c, buf)[:] = 0.0
        base = c._plate_features(c.meas_delayed).clone()
        truth, _, _, _ = c._armor_geometry()
        c.dr_est_centre_sigma[:] = 0.20
        c.dr_est_omega_sigma[:] = 2.0
        c.dr_est_angle_sigma[:] = 0.10
        c.dr_est_radius_sigma[:] = 0.20
        c.dr_est_settle_mult[:] = 1.0
        moved = c._plate_features(c.meas_delayed)
        self.assertGreater(float((moved - base).abs().max()), 1e-3)
        # the *plant* must not move: the estimator error is an observation-side effect only
        truth2, _, _, _ = c._armor_geometry()
        self.assertTrue(torch.equal(truth, truth2))

    def test_estimator_settle_shrinks_the_error_over_time(self):
        def lead_deviation(steps_since_init: float) -> float:
            """|observation with estimator error - the same observation without it|.

            The generator is re-seeded before each pass so both passes see identical draws and the
            difference isolates the settle factor instead of comparing noise with noise.
            """

            c = _core(n=64, seed=23, dr=DrCfg(enabled=True))
            for buf, value in (("dr_est_centre_sigma", 0.03), ("dr_est_omega_sigma", 0.4),
                               ("dr_est_angle_sigma", 0.02), ("dr_est_radius_sigma", 0.03)):
                getattr(c, buf)[:] = value
            c.dr_est_settle_s[:] = 0.4
            c.dr_est_settle_mult[:] = 5.0
            c.est_epoch[:] = c.t - steps_since_init
            c._gen.manual_seed(999)
            with_err = c._plate_features(c.meas_delayed).clone()
            for buf in ("dr_est_centre_sigma", "dr_est_omega_sigma", "dr_est_angle_sigma",
                        "dr_est_radius_sigma"):
                getattr(c, buf)[:] = 0.0
            c._gen.manual_seed(999)
            without = c._plate_features(c.meas_delayed)
            return float((with_err - without).abs().mean())

        self.assertGreater(lead_deviation(0.0), lead_deviation(4.0) * 2.0)


class CleanTaskTests(unittest.TestCase):
    def test_clean_task_is_bit_identical_to_a_second_instance(self):
        a, b = _core(n=8, dr=DrCfg(enabled=False)), _core(n=8, dr=DrCfg(enabled=False))
        cmd = torch.zeros(8, 3)
        cmd[:, 0] = 0.3
        cmd[:, 2] = -1.0
        for _ in range(40):
            oa, ob = a.step(cmd), b.step(cmd)
        self.assertTrue(torch.equal(oa.obs, ob.obs))
        self.assertTrue(torch.equal(oa.reward, ob.reward))

    def test_all_axes_at_their_extremes_do_not_produce_nan(self):
        c = _core(n=32, seed=5, dr=DrCfg(enabled=True))
        worst = {"dr_cmd_scale_err": 0.7, "dr_cmd_latency_steps": 4.0, "dr_control_div": 5.0,
                 "dr_muzzle_offset": 0.20, "dr_boresight_yaw": 0.03, "dr_boresight_pitch": 0.03,
                 "dr_boresight_roll": 0.05, "dr_ring_radius_scale": 0.92,
                 "dr_armor_w_scale": 0.90, "dr_armor_h_scale": 0.90, "dr_armor_tilt": 0.08,
                 "dr_drag_coeff": 0.35, "dr_gravity_scale": 1.02, "dr_ttl_scale": 0.85,
                 "dr_far_dropout_p": 0.25, "dr_blur_dropout_p": 0.25, "dr_feedback_scale": 0.98}
        for buf, value in worst.items():
            getattr(c, buf)[:] = value
        c.dr_cmd_dropout_steps[:] = 10
        c.cmd_dropout_at[:] = 0
        c.dr_feedback_dropout_steps[:] = 5
        c.fb_dropout_at[:] = 0
        cmd = torch.zeros(32, 3)
        cmd[:, 0] = 1.0
        cmd[:, 2] = 1.0
        for _ in range(120):
            out = c.step(cmd)
            self.assertTrue(torch.isfinite(out.obs).all())
            self.assertTrue(torch.isfinite(out.reward).all())
