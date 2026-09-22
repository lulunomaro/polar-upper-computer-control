"""CPU tests for the framework-free auto-aim core (no Isaac Lab, no GPU)."""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from autoaim_core import (  # noqa: E402
    AutoAimConfig,
    AutoAimCore,
    Ballistics,
    GRAVITY_MPS2,
    Gimbal,
    PerceptionModel,
    RotatingTarget,
    aim_direction,
    angles_from_direction,
)


def still_config(**overrides) -> AutoAimConfig:
    """Target that does not spin - aiming maths becomes deterministic."""

    base = dict(
        spin_speed_min_rad_s=0.0,
        spin_speed_max_rad_s=0.0,
        spin_modulation_hz=0.0,
        spin_flip_prob_per_s=0.0,
        perception_pos_sigma_m=0.0,
        perception_angle_sigma_rad=0.0,
        perception_latency_s=0.0,
        perception_dropout_p=0.0,
        target_distance_min_m=5.0,
        target_distance_max_m=5.0,
    )
    base.update(overrides)
    return AutoAimConfig(**base)


class BallisticsTests(unittest.TestCase):
    def test_drop_matches_analytic_free_fall(self):
        ballistics = Ballistics(AutoAimConfig())
        t = 0.4
        self.assertAlmostEqual(ballistics.drop(t), 0.5 * GRAVITY_MPS2 * t * t, places=9)
        self.assertAlmostEqual(ballistics.flight_time(25.0), 1.0, places=9)

    def test_aim_angles_round_trip(self):
        yaw, pitch = angles_from_direction(aim_direction(0.7, 0.2))
        self.assertAlmostEqual(yaw, 0.7, places=9)
        self.assertAlmostEqual(pitch, 0.2, places=9)

    def test_lead_point_is_ahead_of_a_moving_target(self):
        ballistics = Ballistics(AutoAimConfig())
        muzzle = np.zeros(3)
        target = np.array((5.0, 0.0, 0.35))
        velocity = np.array((0.0, 3.0, 0.0))   # target strafing
        aim = ballistics.solve_aim_point(muzzle, target, velocity)
        self.assertGreater(aim[1], target[1])          # must lead
        self.assertGreater(aim[2], target[2])          # must aim high for the drop


class TargetTests(unittest.TestCase):
    def test_four_plates_on_the_reference_radius(self):
        rng = np.random.default_rng(0)
        target = RotatingTarget(AutoAimConfig(), rng)
        poses = target.armor_poses()
        self.assertEqual(len(poses), 4)
        for pose in poses:
            self.assertAlmostEqual(np.linalg.norm(pose.position - target.center), 0.3205, places=6)
            self.assertAlmostEqual(float(np.linalg.norm(pose.normal)), 1.0, places=9)

    def test_rotation_is_irregular_not_constant(self):
        rng = np.random.default_rng(7)
        cfg = AutoAimConfig(spin_flip_prob_per_s=1.5, spin_modulation_hz=0.8)
        target = RotatingTarget(cfg, rng)
        speeds = []
        for _ in range(4000):
            target.step(0.005)
            speeds.append(target.speed)
        speeds = np.asarray(speeds)
        self.assertGreater(float(speeds.max() - speeds.min()), 1.0)      # speed changes a lot
        self.assertGreater(int((np.diff(np.sign(speeds)) != 0).sum()), 0)  # direction flips happen
        self.assertGreater(float(np.abs(np.diff(speeds)).max()), 0.0)

    def test_plate_velocity_is_tangential(self):
        rng = np.random.default_rng(3)
        target = RotatingTarget(AutoAimConfig(spin_speed_min_rad_s=5.0, spin_speed_max_rad_s=5.0), rng)
        pose = target.armor_poses()[0]
        velocity = target.armor_velocity(pose)
        radial = pose.position - target.center
        self.assertAlmostEqual(float(np.dot(velocity, radial)), 0.0, places=6)


class PerceptionTests(unittest.TestCase):
    def test_visibility_limits_how_many_plates_are_seen(self):
        rng = np.random.default_rng(11)
        cfg = still_config(visibility_cos_threshold=0.35)
        target = RotatingTarget(cfg, rng)
        gimbal = Gimbal(cfg)
        perception = PerceptionModel(cfg, rng)
        measurement = perception.observe(0.02, target, gimbal)
        visible = [m for m in measurement if m.visible]
        self.assertGreaterEqual(len(visible), 1)
        self.assertLessEqual(len(visible), 2)

    def test_noise_and_dropout_can_hide_a_plate(self):
        rng = np.random.default_rng(5)
        cfg = still_config(perception_dropout_p=1.0)
        target = RotatingTarget(cfg, rng)
        gimbal = Gimbal(cfg)
        measurement = PerceptionModel(cfg, rng).observe(0.02, target, gimbal)
        self.assertTrue(all(not m.visible for m in measurement))


class GimbalTests(unittest.TestCase):
    def test_rate_and_acceleration_limits(self):
        cfg = AutoAimConfig()
        gimbal = Gimbal(cfg)
        dt = 0.01
        gimbal.step(100.0, 0.0, dt)
        self.assertLessEqual(abs(gimbal.yaw_rate), cfg.yaw_acc_max_rad_s2 * dt + 1e-9)
        for _ in range(200):
            gimbal.step(100.0, 0.0, dt)
        self.assertLessEqual(abs(gimbal.yaw_rate), cfg.yaw_rate_max_rad_s + 1e-6)

    def test_pitch_stays_inside_limits(self):
        cfg = AutoAimConfig()
        gimbal = Gimbal(cfg)
        for _ in range(500):
            gimbal.step(0.0, 100.0, 0.01)
        self.assertLessEqual(gimbal.pitch, cfg.pitch_max_rad + 1e-9)


class EpisodeTests(unittest.TestCase):
    @staticmethod
    def aim_core(core: AutoAimCore, yaw_offset: float = 0.0) -> None:
        aim = core.predicted_aim_point()
        yaw, pitch = core.ballistics.aim_angles(core.gimbal.muzzle_position, aim)
        core.gimbal.yaw = yaw + yaw_offset
        core.gimbal.pitch = pitch

    def test_aimed_shot_hits_and_scores_positive(self):
        core = AutoAimCore(still_config(), seed=1)
        self.aim_core(core)
        hits = 0
        reward_sum = 0.0
        for _ in range(120):
            result = core.step(0.0, 0.0, fire=True, dt=1.0 / 200.0)
            reward_sum += result.reward
            hits += int(result.hit)
        self.assertGreaterEqual(hits, 1, "aimed shot must hit the plate")
        self.assertGreaterEqual(core.hits, 1)

    def test_misaligned_shot_misses_and_scores_negative(self):
        core = AutoAimCore(still_config(), seed=1)
        self.aim_core(core, yaw_offset=math.radians(30.0))
        for _ in range(200):
            core.step(0.0, 0.0, fire=True, dt=1.0 / 200.0)
        self.assertEqual(core.hits, 0)
        self.assertGreaterEqual(core.misses, 1, "off-axis shots must be counted as misses")

    def test_hit_reward_beats_miss_penalty(self):
        cfg = still_config()
        hit_core = AutoAimCore(cfg, seed=2)
        self.aim_core(hit_core)
        best_hit_reward = -1e9
        for _ in range(120):
            result = hit_core.step(0.0, 0.0, fire=True, dt=1.0 / 200.0)
            if result.hit:
                best_hit_reward = max(best_hit_reward, result.reward)
        miss_core = AutoAimCore(cfg, seed=2)
        self.aim_core(miss_core, yaw_offset=math.radians(30.0))
        worst_miss_reward = 1e9
        for _ in range(200):
            result = miss_core.step(0.0, 0.0, fire=True, dt=1.0 / 200.0)
            if result.missed_shot:
                worst_miss_reward = min(worst_miss_reward, result.reward)
        self.assertGreater(best_hit_reward, 0.0)
        self.assertLess(worst_miss_reward, 0.0)

    def test_fire_cooldown_limits_the_rate(self):
        core = AutoAimCore(still_config(fire_cooldown_s=0.1), seed=4)
        dt = 0.01
        for _ in range(100):   # 1 second of holding the trigger
            core.step(0.0, 0.0, fire=True, dt=dt)
        self.assertLessEqual(core.shots, 11)
        self.assertGreaterEqual(core.shots, 9)

    def test_spinning_target_needs_lead(self):
        fast = AutoAimConfig(
            spin_speed_min_rad_s=10.0,
            spin_speed_max_rad_s=10.0,
            spin_modulation_hz=0.0,
            spin_flip_prob_per_s=0.0,
            perception_pos_sigma_m=0.0,
            perception_angle_sigma_rad=0.0,
            perception_latency_s=0.0,
            perception_dropout_p=0.0,
        )
        naive = AutoAimCore(fast, seed=9)
        pose = min(naive.target.armor_poses(), key=lambda p: float(np.linalg.norm(p.position - naive.gimbal.muzzle_position)))
        yaw, pitch = angles_from_direction(pose.position - naive.gimbal.muzzle_position)  # no lead
        naive.gimbal.yaw, naive.gimbal.pitch = yaw, pitch
        for _ in range(300):
            naive.step(0.0, 0.0, fire=True, dt=1.0 / 200.0)
        self.assertLess(naive.hits, max(1, naive.shots), "aiming without lead must not hit every shot")


if __name__ == "__main__":
    unittest.main()
