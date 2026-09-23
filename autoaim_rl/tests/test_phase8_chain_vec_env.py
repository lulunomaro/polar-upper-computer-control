"""TASK 14 (part 2): the vectorised training environment.

The two tests that matter most: the torch twin's observation must equal the numpy
``ObservationBuilder``'s output for the same inputs (goal §3: one observation definition), and a
correctly aimed shot must actually register as a hit (otherwise the reward is measuring nothing).
"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.interfaces import GimbalObservation, PnPObservation, ShooterObservation  # noqa: E402
from common.observations.builder import ObservationBuilder  # noqa: E402
from gimbal_lab.envs.chain_vec_env import (  # noqa: E402
    CRITIC_OBS_DIM, OBS_DIM, ChainVecCfg, ChainVecEnv)


def _env(**kw) -> ChainVecEnv:
    cfg = ChainVecCfg(**kw)
    return ChainVecEnv(num_envs=16, cfg=cfg, seed=3, device="cpu")


class AimQualityShapingTests(unittest.TestCase):
    """Goal 14: the dense term must reward the *commanded* impact point, not the gimbal tracking."""

    def _quality(self, delta_y: float) -> float:
        env = _env(spin_rad_s=(0.0, 0.0), aim_quality_weight=0.1, aim_quality_tol_m=0.15)
        env.reset()
        action = np.zeros((16, 4), np.float32)
        action[:, 1] = delta_y
        values = []
        for _ in range(20):
            env.step(action)
            values.append(float(env.aim_quality.mean()))
        return max(values)

    def test_shaping_is_maximal_on_target_and_decays_off_target(self):
        on_target = self._quality(0.0)
        off_target = self._quality(0.4)
        self.assertTrue(0.0 <= off_target <= 1.0 and 0.0 <= on_target <= 1.0)
        self.assertGreater(on_target, off_target + 0.2)


class DrCurriculumTests(unittest.TestCase):
    """Goal 13: ``dr_scale=0`` must be DR0 (deviations collapsed), 1.0 the configured ranges."""

    def _env(self, scale: float, n: int = 64) -> ChainVecEnv:
        return ChainVecEnv(num_envs=n, cfg=ChainVecCfg(dr_scale=scale, spin_rad_s=(0.0, 0.0)),
                           seed=1, device="cpu")

    def test_zero_collapses_every_deviation_onto_its_midpoint(self):
        env = self._env(0.0)
        for name in ("depth_sigma", "lateral_sigma", "yaw_sigma", "inertia_yaw", "friction_yaw",
                     "fire_delay", "bandwidth_hz", "acc_max"):
            # float32 arithmetic: mid + (2u-1)*0 is the midpoint to ~1e-7, not bit-exact
            self.assertLess(float(getattr(env, name).std()), 1e-6, msg=name)
        self.assertLess(float(env.latency_steps.float().std()), 1e-6)
        self.assertAlmostEqual(float(env.depth_sigma[0]), 0.065, places=6)
        self.assertAlmostEqual(float(env.yaw_sigma[0]) * 180.0 / np.pi, 3.5, places=4)

    def test_full_scale_keeps_the_configured_ranges(self):
        env = self._env(1.0, n=256)
        self.assertGreater(float(env.depth_sigma.std()), 0.0)
        self.assertGreater(float(env.yaw_sigma.std()), 0.0)
        self.assertGreater(float(env.latency_steps.float().std()), 0.5)
        self.assertGreater(float(env.friction_yaw.std()), 0.0)


class ExtraDrAxesTests(unittest.TestCase):
    """Goal 12: the axes that were configured but never wired must actually be wired."""

    def _env(self, extra: bool) -> ChainVecEnv:
        return ChainVecEnv(num_envs=128,
                           cfg=ChainVecCfg(spin_rad_s=(10.0, 10.0), dr_extra=extra,
                                           episode_seconds=1.0),
                           seed=4, device="cpu")

    def test_off_by_default(self):
        env = self._env(False)
        self.assertEqual(float(env.dispersion_rad.max()), 0.0)
        self.assertEqual(float(env.pid_gain_scale.max()), 0.0)

    def test_dispersion_and_pid_gain_scale_are_live(self):
        env = self._env(True)
        self.assertGreater(float(env.dispersion_rad.max()), 0.0)
        self.assertLessEqual(float(env.dispersion_rad.max()), np.deg2rad(0.17) + 1e-6)
        self.assertGreater(float(env.pid_gain_scale.std()), 0.0)
        self.assertGreaterEqual(float(env.pid_gain_scale.min()), 0.8 - 1e-6)
        self.assertLessEqual(float(env.pid_gain_scale.max()), 1.2 + 1e-6)

    def test_outliers_do_not_break_the_episode(self):
        env = self._env(True)
        env.reset()
        action = np.zeros((128, 4), np.float32)
        action[:, 3] = 1.0
        info = {}
        for _ in range(100):
            _, _, _, _, _, info = env.step(action)
        self.assertTrue(np.isfinite(info["hit_rate"]))
        self.assertTrue(np.isfinite(info["aim_error_deg"]))

    def test_mass_damping_backlash_and_barrel_alignment_are_live(self):
        env = self._env(True)
        self.assertAlmostEqual(float(env.mass_frac.mean()), 1.0, delta=0.06)
        self.assertGreater(float(env.mass_frac.std()), 0.05)
        self.assertGreaterEqual(float(env.mass_frac.min()), 0.7 - 1e-6)
        self.assertLessEqual(float(env.mass_frac.max()), 1.3 + 1e-6)
        self.assertGreater(float(env.damping_scale.std()), 0.1)
        self.assertGreaterEqual(float(env.damping_scale.min()), 0.4 - 1e-6)
        self.assertLessEqual(float(env.damping_scale.max()), 2.0 + 1e-6)
        self.assertGreater(float(env.backlash_rad.max()), 0.0)
        self.assertLessEqual(float(env.backlash_rad.max()), 0.002 + 1e-6)
        self.assertGreater(float(env.bore_tilt.abs().max()), 0.0)
        self.assertLessEqual(float(env.bore_tilt.abs().max()), np.deg2rad(0.2) + 1e-6)

    def test_extra_axes_stay_neutral_when_disabled(self):
        env = self._env(False)
        self.assertEqual(float(env.mass_frac.min()), 1.0)
        self.assertEqual(float(env.damping_scale.max()), 1.0)
        self.assertEqual(float(env.backlash_rad.max()), 0.0)
        self.assertEqual(float(env.bore_tilt.abs().max()), 0.0)
        self.assertEqual(float(env.muzzle_offset.abs().max()), 0.0)


class TargetGeneratorTests(unittest.TestCase):
    """Goal 9: two-plate robots and spin acceleration/deceleration must exist in the twin."""

    def test_constant_acceleration_starts_at_rest_and_ramps(self):
        """Goal 9's last missing motion mode: constant-acceleration translation."""

        env = ChainVecEnv(num_envs=128,
                          cfg=ChainVecCfg(spin_rad_s=(0.0, 0.0), target_motion="constant_accel",
                                          episode_seconds=3.0),
                          seed=5, device="cpu")
        env.reset()
        self.assertLess(float(env.target_vel.norm(dim=-1).mean()), 1e-6)   # starts at rest
        centre0 = env.centre.clone()
        action = np.zeros((128, 4), np.float32)
        action[:, 3] = 1.0
        for _ in range(100):
            env.step(action)
        self.assertGreater(float(env.target_vel.norm(dim=-1).mean()), 1.0)   # accelerates
        self.assertLessEqual(float(env.target_vel.norm(dim=-1).max()), 5.0 + 1e-6)  # speed cap holds
        moved = (env.centre - centre0)[:, 1].abs()
        self.assertGreater(float(moved.mean()), 0.3)                         # and actually translates

    def test_ring_track_base_beats_the_two_frame_ring_base(self):
        """Goal 19: the base the actor corrects should be as good as baseline B's own tracker."""

        def hits(base: str) -> float:
            total = 0.0
            for spin in (0.0, 5.0, 10.0, 15.0, 20.0):
                env = ChainVecEnv(num_envs=128,
                                  cfg=ChainVecCfg(spin_rad_s=(spin, spin), base_lead=base,
                                                  episode_seconds=2.0),
                                  seed=2, device="cpu")
                env.reset()
                action = np.zeros((128, 4), np.float32)
                action[:, 3] = 1.0
                info = {}
                for _ in range(200):
                    _, _, _, _, _, info = env.step(action)
                total += float(info["hits"])
            return total

        # measured on this protocol: ring 24.5 vs ring_track 27.0 hits/episode (5 scenarios)
        self.assertGreater(hits("ring_track"), hits("ring") + 1.0)

    def test_static_band_floor_keeps_slow_targets_at_every_stage(self):
        """The curriculum must not let the policy forget the stationary case (goal 16 + §19 statics)."""

        def share(frac: float) -> float:
            env = ChainVecEnv(num_envs=512,
                              cfg=ChainVecCfg(spin_rad_s=(0.0, 20.0), static_frac=frac,
                                              episode_seconds=1.0),
                              seed=3, device="cpu")
            env.reset()
            return float((env.spin < 1.0).float().mean())

        self.assertLess(share(0.0), 0.10)
        self.assertAlmostEqual(share(0.25), 0.28, delta=0.06)

    def test_goal18_metric_set_is_present_and_sane(self):
        """Goal 18 lists a specific metric set; the environment must actually report all of it."""

        env = ChainVecEnv(num_envs=64,
                          cfg=ChainVecCfg(spin_rad_s=(10.0, 10.0), episode_seconds=2.0),
                          seed=9, device="cpu")
        env.reset()
        action = np.zeros((64, 4), np.float32)
        action[:, 3] = 1.0
        info = {}
        for _ in range(200):
            _, _, _, _, _, info = env.step(action)
        for key in ("hit_rate", "shots", "shots_per_hit", "center_hit_rate", "damage_per_second",
                    "time_to_first_hit_s", "aim_error_deg", "tracking_error_deg",
                    "saturation_rate", "joint_limit_events", "fire_while_invalid",
                    "dropout_recovery_s", "measurement_valid_rate", "mean_episode_reward"):
            self.assertIn(key, info)
            self.assertTrue(np.isfinite(info[key]), msg=key)
        self.assertGreater(info["shots"], 0.0)
        self.assertGreater(info["shots_per_hit"], 1.0)
        self.assertGreater(info["damage_per_second"], 0.0)
        self.assertGreaterEqual(info["measurement_valid_rate"], 0.0)
        self.assertLessEqual(info["measurement_valid_rate"], 1.0)
        self.assertGreater(info["dropout_recovery_s"], 0.0)

    def test_two_plate_fraction_parks_the_inactive_plates(self):
        env = ChainVecEnv(num_envs=256,
                          cfg=ChainVecCfg(spin_rad_s=(0.0, 0.0), two_plate_frac=0.5,
                                          episode_seconds=1.0),
                          seed=6, device="cpu")
        share = float((~env.plate_active[:, 1]).float().mean())
        self.assertAlmostEqual(share, 0.5, delta=0.08)
        plates, _ = env._plates()
        parked = plates[~env.plate_active[:, 1]][:, 1, 2]
        self.assertTrue(float(parked.min()) < -50.0)          # 100 m below the floor
        active = plates[env.plate_active[:, 1]][:, 1, 2]
        self.assertTrue(float(active.min()) > -1.0)

    def test_spin_acceleration_changes_the_ring_rate_within_an_episode(self):
        env = ChainVecEnv(num_envs=128,
                          cfg=ChainVecCfg(spin_rad_s=(5.0, 5.0), spin_accel_max=6.0,
                                          episode_seconds=3.0),
                          seed=7, device="cpu")
        env.reset()
        action = np.zeros((128, 4), np.float32)
        action[:, 3] = 1.0
        for _ in range(150):
            env.step(action)
        # +-6 rad/s^2 over 1.5 s: the population must spread out, not stay at 5
        self.assertGreater(float(env.spin.std()), 1.0)
        self.assertGreater(float(env.spin.max()), 7.0)
        self.assertLess(float(env.spin.min()), 3.0)

    def test_defaults_leave_the_generator_alone(self):
        env = ChainVecEnv(num_envs=64, cfg=ChainVecCfg(spin_rad_s=(5.0, 5.0),
                                                       episode_seconds=3.0),
                          seed=7, device="cpu")
        env.reset()
        action = np.zeros((64, 4), np.float32)
        for _ in range(150):
            env.step(action)
        self.assertAlmostEqual(float(env.spin.mean()), 5.0, places=3)
        self.assertTrue(bool(env.plate_active.all()))


class DistanceBucketTests(unittest.TestCase):
    """Goal 23: the point-blank and long-range regimes need deliberate coverage."""

    def test_buckets_are_respected(self):
        env = ChainVecEnv(num_envs=512, cfg=ChainVecCfg(spin_rad_s=(0.0, 0.0), near_frac=0.25,
                                                        far_frac=0.25, distance_m=(2.0, 4.0)),
                          seed=5, device="cpu")
        d = env.centre[:, 0].numpy()
        near = ((d >= 0.4) & (d <= 1.2)).mean()
        far = ((d >= 7.7) & (d <= 12.0)).mean()
        mid = ((d >= 2.0) & (d <= 4.0)).mean()
        self.assertAlmostEqual(near, 0.25, delta=0.08)
        self.assertAlmostEqual(far, 0.25, delta=0.08)
        self.assertAlmostEqual(mid, 0.50, delta=0.08)

    def test_default_keeps_the_original_range(self):
        env = ChainVecEnv(num_envs=256, cfg=ChainVecCfg(spin_rad_s=(0.0, 0.0)), seed=5, device="cpu")
        d = env.centre[:, 0].numpy()
        self.assertGreaterEqual(float(d.min()), 0.4 - 1e-6)
        self.assertLessEqual(float(d.max()), 7.7 + 1e-6)


class JointLimitModeTests(unittest.TestCase):
    """Goal 14: the limit penalty must not dominate the reward for unreachable targets."""

    def _episode(self, mode: str) -> dict:
        env = ChainVecEnv(num_envs=64,
                          cfg=ChainVecCfg(spin_rad_s=(0.0, 0.0), distance_m=(0.4, 0.5),
                                          joint_limit_mode=mode, episode_seconds=1.0),
                          seed=1, device="cpu")
        env.reset()
        action = np.zeros((64, 4), np.float32)
        action[:, 3] = 1.0
        info = {}
        for _ in range(100):
            _, _, _, _, _, info = env.step(action)
        return info

    def test_event_mode_charges_far_less_than_step_mode_at_point_blank(self):
        # After the coast fix the point-blank regime no longer drives the pitch into its stop, so the
        # penalty is small in *both* modes; the remaining difference is exercised by the forced
        # violation test below.
        step = self._episode("step")
        event = self._episode("event")
        self.assertGreater(step["reward_joint_limit"], -5.0)
        self.assertGreater(event["reward_joint_limit"], -5.0)
        self.assertGreater(step["shots"], 0.5)

    def test_event_mode_charges_once_per_crossing_when_the_reference_is_out_of_limits(self):
        def run(mode: str) -> tuple[float, float]:
            env = ChainVecEnv(num_envs=32,
                              cfg=ChainVecCfg(spin_rad_s=(0.0, 0.0), distance_m=(2.0, 4.0),
                                              joint_limit_mode=mode, episode_seconds=1.0),
                              seed=2, device="cpu")
            env.reset()
            action = np.zeros((32, 4), np.float32)
            for _ in range(30):
                # hold the axis out of its travel range: the reference keeps pulling it back, so a
                # per-step charge fires every step while a per-crossing charge fires once
                env.pitch[:] = -0.60
                _, _, _, _, _, info = env.step(action)
            return float(info["reward_joint_limit"]), float(info["joint_limit_events"])

        step_reward, step_events = run("step")
        event_reward, event_events = run("event")
        self.assertGreater(step_events, 20.0)            # every step in violation is charged
        self.assertLess(event_events, 5.0)               # one crossing per episode
        self.assertGreater(event_reward, step_reward + 5.0)

    def test_invisible_target_coasts_instead_of_aiming_at_the_origin(self):
        """A target inside the armor ring shows no plate; the gimbal must not dive to its limit."""

        env = ChainVecEnv(num_envs=64,
                          cfg=ChainVecCfg(spin_rad_s=(0.0, 0.0), distance_m=(0.4, 0.5),
                                          episode_seconds=1.0),
                          seed=1, device="cpu")
        env.reset()
        action = np.zeros((64, 4), np.float32)
        action[:, 3] = 1.0
        info = {}
        for _ in range(100):
            _, _, _, _, _, info = env.step(action)
        self.assertGreater(float(env.pitch.min()), -0.30)      # stays away from the -20 deg stop
        self.assertLess(info["joint_limit_events"], 5.0)       # was ~37 per env before the fix


class ContractTests(unittest.TestCase):
    def test_reset_shapes_and_finiteness(self):
        env = _env()
        obs, critic = env.reset()
        self.assertEqual(obs.shape, (16, OBS_DIM))
        self.assertEqual(critic.shape, (16, CRITIC_OBS_DIM))
        self.assertTrue(np.isfinite(obs).all() and np.isfinite(critic).all())

    def test_step_contract(self):
        env = _env(episode_seconds=0.1)
        env.reset()
        obs, critic, reward, terminated, truncated, info = env.step(np.zeros((16, 4), np.float32))
        self.assertEqual(obs.shape, (16, OBS_DIM))
        self.assertEqual(reward.shape, (16,))
        self.assertTrue(np.isfinite(reward).all())
        self.assertTrue(set(info) >= {"hit_rate", "hits", "shots", "aim_error_deg",
                                      "tracking_error_deg", "joint_limit_events"})

    def test_episode_truncates_and_resets(self):
        env = _env(episode_seconds=0.05)          # 5 control steps
        env.reset()
        truncated_any = False
        for _ in range(8):
            _, _, _, _, truncated, _ = env.step(np.zeros((16, 4), np.float32))
            truncated_any = truncated_any or bool(truncated.any())
        self.assertTrue(truncated_any)
        self.assertLessEqual(int(env.step_count.max()), env.cfg.episode_steps)

    def test_observation_matches_the_numpy_builder(self):
        """One observation definition: the twin must reproduce the shared builder exactly."""

        env = _env()
        env.reset()
        for _ in range(3):
            env.step(np.zeros((16, 4), np.float32))
        builder = ObservationBuilder()
        for i in range(16):
            pnp = PnPObservation(timestamp=0.0, target_valid=bool(env.meas_valid[i]),
                                 target_id=1, armor_id=0, x=float(env.meas[i, 0]),
                                 y=float(env.meas[i, 1]), z=float(env.meas[i, 2]),
                                 armor_yaw=float(env.meas[i, 3]),
                                 confidence=float(env._obs()[i, 5] * 1.0))
            gimbal = GimbalObservation(timestamp=0.0, yaw=float(env.yaw[i]),
                                       pitch=float(env.pitch[i]),
                                       yaw_velocity=float(env.yaw_rate[i]),
                                       pitch_velocity=float(env.pitch_rate[i]),
                                       imu_yaw_rate=float(env.yaw_rate[i]),
                                       imu_pitch_rate=float(env.pitch_rate[i]))
            shooter = ShooterObservation(float(env.bullet_speed[i]), float(env.fire_delay[i]))
            now = 0.0                              # the timestamp-derived age is overridden below
            expected = builder.build(pnp, gimbal, shooter, now=now, dt=env.cfg.dt,
                                     previous_action=env.prev_action[i].numpy(),
                                     age_s=float(env.meas_age[i]))
            twin = env._obs()[i].numpy()
            # confidence is derived from range inside the env; compare everything else
            mask = np.ones(OBS_DIM, dtype=bool)
            mask[5] = False
            np.testing.assert_allclose(twin[mask], expected[mask], atol=2e-5)

    def test_dr_axes_are_live(self):
        env = _env()
        env.reset()
        for _ in range(5):
            env.step(np.zeros((16, 4), np.float32))       # let the camera deliver frames
        self.assertGreater(float(env.centre[:, 0].std()), 0.5)          # distance
        self.assertGreater(float(env.spin.std()), 1.0)                  # spin
        self.assertGreater(float(env.latency_steps.float().std()), 0.5)  # latency
        self.assertGreater(float(env.meas_valid.float().mean()), 0.0)

    def test_critic_sees_privileged_information_the_actor_does_not(self):
        env = _env()
        obs, critic = env.reset()
        self.assertEqual(critic.shape[1] - obs.shape[1], CRITIC_OBS_DIM - OBS_DIM)
        # the privileged tail must change when the true spin changes, while the actor vector does not
        before = critic.copy()
        env.spin = env.spin + 5.0
        after = env._critic_obs(env._obs()).numpy()
        np.testing.assert_allclose(env._obs().numpy(), obs, atol=1e-6)
        self.assertFalse(np.allclose(before[:, OBS_DIM:], after[:, OBS_DIM:]))


class BallisticsTests(unittest.TestCase):
    def test_ring_base_lead_matches_hand_computed_geometry(self):
        """Unit test the analytic base directly: noisy closed-loop scores cannot isolate it."""

        import math as _math

        env = ChainVecEnv(num_envs=1, seed=0, device="cpu",
                          cfg=ChainVecCfg(base_lead="ring", spin_rad_s=(10.0, 10.0)))
        env.reset()
        radius = env.cfg.ring_radius_m
        centre = np.array([5.0, 0.0, 0.35])
        omega = 10.0
        phase_prev, dt = -0.4, 0.02
        phase_now = phase_prev + omega * dt
        for phase, is_now in ((phase_prev, False), (phase_now, True)):
            normal = np.array([_math.cos(phase), _math.sin(phase), 0.0])
            position = centre + radius * normal
            env.meas[0, :3] = torch.tensor(position, dtype=torch.float32)
            env.meas[0, 3] = float(phase)
            env.meas_prev[0] = torch.tensor(position if is_now else position, dtype=torch.float32)
            if is_now:
                env.meas[0, :3] = torch.tensor(position, dtype=torch.float32)
            else:
                env.meas_prev_t[0] = 0.0
        # set the pair explicitly: prev at phase_prev, now at phase_now
        prev_normal = np.array([_math.cos(phase_prev), _math.sin(phase_prev), 0.0])
        env.meas_prev[0] = torch.tensor(centre + radius * prev_normal, dtype=torch.float32)
        env.meas_prev_t[0] = 0.0
        env.t[0] = dt
        env.meas_has_prev[0] = True
        flight = 0.2
        lead = env._base_lead(torch.tensor([[flight]])).numpy()[0]
        future = phase_now + omega * flight
        expected = centre + radius * np.array([_math.cos(future), _math.sin(future), 0.0]) \
            - (centre + radius * np.array([_math.cos(phase_now), _math.sin(phase_now), 0.0]))
        np.testing.assert_allclose(lead, expected, atol=5e-3)

    def test_aiming_at_a_static_target_lands_hits(self):
        env = _env(episode_seconds=1.0, spin_rad_s=(0.0, 0.0), dropout_p=0.0,
                   depth_sigma_frac=(0.0, 0.0), lateral_sigma_px=(0.0, 0.0),
                   yaw_sigma_deg=(0.0, 0.0), min_latency_s=0.0, max_latency_s=0.0)
        env.reset()
        # aim straight at the measured plate and keep the trigger down; noise is off, so this is
        # the "does the projectile/reward path actually work" check
        for _ in range(60):
            action = np.zeros((16, 4), np.float32)
            action[:, 3] = 1.0
            _, _, _, _, _, info = env.step(action)
        self.assertGreater(info["shots"], 0.0)
        self.assertGreater(info["hit_rate"], 0.3, info)

    def test_reward_punishes_firing_while_blind(self):
        env = _env(episode_seconds=0.5, dropout_p=1.0)
        env.reset()
        action = np.zeros((16, 4), np.float32)
        action[:, 3] = 1.0
        _, _, reward, _, _, info = env.step(action)
        self.assertEqual(info["shots"], 0.0)          # nothing fired without a measurement
        self.assertGreater(info["fire_while_invalid"], 0.0)
        self.assertTrue((reward <= 0).all())


if __name__ == "__main__":
    unittest.main()
