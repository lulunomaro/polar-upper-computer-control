"""TASK 12 acceptance: the virtual PnP sensor (goal §10/§11)."""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.interfaces import GimbalObservation, ShooterObservation  # noqa: E402
from common.observations.builder import ObservationBuilder  # noqa: E402
from perception.virtual_pnp import CameraIntrinsics, VirtualPnPConfig, VirtualPnPSensor  # noqa: E402


def clean_cfg(**kw) -> VirtualPnPConfig:
    base = dict(depth_sigma_frac=(0.0, 0.0), lateral_sigma_px=(0.0, 0.0),
                yaw_sigma_deg=(0.0, 0.0), depth_bias_frac=(0.0, 0.0), xyz_bias_m=(0.0, 0.0),
                yaw_bias_deg=(0.0, 0.0), latency_s=(0.0, 0.0), jitter_s=0.0,
                dropout_p=0.0, outlier_p=0.0)
    base.update(kw)
    return VirtualPnPConfig(**base)


def plate_at(x: float, y: float = 0.0, z: float = 0.35) -> np.ndarray:
    return np.array([x, y, z], dtype=np.float64)


# A plate in front of the muzzle faces *back* at it: its outward normal points along -x, i.e.
# ``armor_yaw = pi``, the same convention the ring's near plate and the twin's face-on test use.  These
# tests used yaw = 0, which is the plate's back -- the sensor now applies the camera model's
# visibility rule (common/measurement_model) and correctly refuses to measure it.
FACING_YAW = math.pi


# The gimbal (camera) sits at firing height, exactly like the real robot, so the plates are on the
# optical axis instead of 19 deg above it (which the real camera would not even see at 1 m).
MUZZLE = [0.0, 0.0, 0.35]


def step_at(sensor: VirtualPnPSensor, t: float, x: float, y: float = 0.0, z: float = 0.35):
    return sensor.step(t, [plate_at(x, y, z)], [FACING_YAW], 0.0, 0.0, muzzle_world=MUZZLE)


class NoiseModelTests(unittest.TestCase):
    def test_depth_noise_grows_with_distance(self):
        cfg = clean_cfg(depth_sigma_frac=(0.05, 0.05))
        sensor = VirtualPnPSensor(config=cfg, seed=1)
        errors = {}
        for distance in (1.0, 8.0):
            sample = VirtualPnPSensor(config=cfg, seed=7)
            errs = []
            for k in range(400):
                obs = step_at(sample, k * 0.01, distance)
                if obs:
                    errs.append(obs[0].position()[0] - distance)
            errors[distance] = float(np.std(errs))
        # multiplicative depth error: the *absolute* sigma must scale with range
        self.assertGreater(errors[8.0], 4.0 * errors[1.0])
        self.assertAlmostEqual(errors[8.0] / errors[1.0], 8.0, delta=2.5)

    def test_depth_bias_is_a_per_run_calibration(self):
        sensor = VirtualPnPSensor(config=clean_cfg(depth_bias_frac=(0.05, 0.05)), seed=3)
        obs = step_at(sensor, 0.0, 4.0)
        self.assertEqual(len(obs), 1)
        self.assertAlmostEqual(obs[0].position()[0], 4.2, places=6)

    def test_lateral_noise_scales_with_range(self):
        cfg = clean_cfg(lateral_sigma_px=(1.0, 1.0))
        near, far = VirtualPnPSensor(config=cfg, seed=5), VirtualPnPSensor(config=cfg, seed=5)
        e_near, e_far = [], []
        for k in range(300):
            o = step_at(near, k * 0.01, 1.0)
            if o:
                e_near.append(o[0].position()[1])
            o = step_at(far, k * 0.01, 8.0)
            if o:
                e_far.append(o[0].position()[1])
        self.assertGreater(np.std(e_far), 4.0 * max(np.std(e_near), 1e-9))


class PipelineBehaviourTests(unittest.TestCase):
    def test_latency_is_a_queue_not_a_random_offset(self):
        cfg = clean_cfg(latency_s=(0.05, 0.05))
        sensor = VirtualPnPSensor(config=cfg, seed=11)
        speed = 2.0
        emitted = None
        for k in range(20):
            t = k * 0.01
            obs = step_at(sensor, t, 4.0, speed * t)
            if obs and t >= 0.05:
                emitted = (t, obs[0])
        self.assertIsNotNone(emitted)
        t_now, obs = emitted
        age = t_now - obs.timestamp
        # the frame is at least `latency` old, and at most one camera period older (the camera
        # runs on its own grid, so the queue can only hand over whole frames)
        self.assertGreaterEqual(age, 0.05 - 1e-9)
        self.assertLessEqual(age, 0.05 + 0.011)
        # and the invariant that matters: the measurement is the world state at its *capture* time
        self.assertAlmostEqual(obs.y, speed * obs.timestamp, places=9)

    def test_dropout_and_burst_dropout(self):
        always = VirtualPnPSensor(config=clean_cfg(dropout_p=1.0), seed=13)
        for k in range(5):
            self.assertEqual(step_at(always, k * 0.01, 4.0), [])
        self.assertEqual(always.frames_emitted, 0)
        self.assertGreater(always.frames_dropped, 0)

        burst = VirtualPnPSensor(config=clean_cfg(burst_dropout_frames=(3, 3)), seed=13)
        self.assertEqual(burst.start_burst(), 3)
        pattern = [len(step_at(burst, k * 0.01, 4.0)) for k in range(5)]
        self.assertEqual(pattern[:3], [0, 0, 0])       # the burst covers three frames
        self.assertEqual(pattern[3], 1)
        self.assertEqual(pattern[4], 1)

    def test_outlier_shifts_the_plate_by_the_configured_angle(self):
        cfg = clean_cfg(outlier_p=1.0, outlier_angle_deg=20.0)
        sensor = VirtualPnPSensor(config=cfg, seed=17)
        obs = step_at(sensor, 0.0, 5.0)
        self.assertEqual(len(obs), 1)
        az = math.atan2(obs[0].y, obs[0].x)
        self.assertAlmostEqual(math.degrees(az), 20.0, places=4)
        self.assertEqual(sensor.outlier_count, 1)

    def test_field_of_view_gating(self):
        sensor = VirtualPnPSensor(config=clean_cfg(), seed=19)
        self.assertEqual(step_at(sensor, 0.0, -4.0), [])                            # behind
        wide = plate_at(4.0 * math.cos(math.radians(60)), 4.0 * math.sin(math.radians(60)))
        self.assertEqual(sensor.step(0.01, [wide], [FACING_YAW], 0.0, 0.0, muzzle_world=MUZZLE), [])
        near_axis = plate_at(4.0, 0.4)
        self.assertEqual(
            len(sensor.step(0.02, [near_axis], [FACING_YAW], 0.0, 0.0, muzzle_world=MUZZLE)), 1)

    def test_a_plate_whose_back_faces_the_camera_is_not_measured(self):
        """The camera model's visibility rule, the one the twin selects with (goal §10).

        Measured 2026-09-25: without this gate the sensor emitted edge-on and back-facing plates, and
        the harness's "highest confidence" then picked one of those in 25-39 % of frames -- which is how
        the MuJoCo Static row read 0.290 while the twin read 0.543.  With the gate the harness measures
        the plate a detector can actually see, and Static reads 0.920 at 6 s.
        """

        sensor = VirtualPnPSensor(config=clean_cfg(), seed=41)
        in_front = plate_at(4.0)
        # yaw 0 puts the plate's outward normal along +x, i.e. pointing away from the muzzle: the
        # detector sees the back of it, not the face.
        self.assertEqual(sensor.step(0.0, [in_front], [0.0], 0.0, 0.0, muzzle_world=MUZZLE), [])
        # and the two side plates of a ring, whose normals are perpendicular to the line of sight
        self.assertEqual(
            sensor.step(0.01, [plate_at(4.0, 0.3205)], [FACING_YAW - 0.5 * math.pi],
                        0.0, 0.0, muzzle_world=MUZZLE), [])
        # the face-on plate, same position, is measured
        self.assertEqual(
            len(sensor.step(0.02, [in_front], [FACING_YAW], 0.0, 0.0, muzzle_world=MUZZLE)), 1)

    def test_timestamp_jitter_is_bounded_and_confidence_falls_with_range(self):
        cfg = clean_cfg(jitter_s=0.002)
        sensor = VirtualPnPSensor(config=cfg, seed=23)
        conf = {}
        for distance in (1.0, 10.0):
            s = VirtualPnPSensor(config=cfg, seed=29)
            o = step_at(s, 0.0, distance)
            self.assertEqual(len(o), 1)
            self.assertLessEqual(abs(o[0].timestamp), 0.002 + 1e-12)
            conf[distance] = o[0].confidence
        self.assertGreater(conf[1.0], conf[10.0])

    def test_observation_feeds_the_shared_builder(self):
        sensor = VirtualPnPSensor(config=clean_cfg(), seed=31)
        obs = sensor.step(0.0, [plate_at(4.0, 0.2)], [FACING_YAW + 0.3], 0.02, -0.01,
                          muzzle_world=MUZZLE)[0]
        gimbal = GimbalObservation(timestamp=0.0, yaw=0.02, pitch=-0.01, yaw_velocity=0.0,
                                   pitch_velocity=0.0, imu_yaw_rate=0.0, imu_pitch_rate=0.0)
        builder = ObservationBuilder()
        vec = builder.build(obs, gimbal, ShooterObservation(25.0, 0.01), now=0.005, dt=0.01,
                            previous_action=[0.0, 0.0, 0.0, -1.0])
        self.assertEqual(vec.shape, (builder.obs_dim,))
        self.assertTrue(np.isfinite(vec).all())
        self.assertEqual(vec[builder.field_names.index("target_valid")], 1.0)

    def test_config_validation(self):
        with self.assertRaises(ValueError):
            VirtualPnPConfig(dropout_p=1.5).validate()
        with self.assertRaises(ValueError):
            VirtualPnPConfig(burst_dropout_frames=(0, 3)).validate()
        with self.assertRaises(ValueError):
            VirtualPnPConfig(latency_s=(0.5, 0.1)).validate()
        with self.assertRaises(ValueError):
            CameraIntrinsics(width_px=0)
        with self.assertRaises(ValueError):
            CameraIntrinsics(fov_h_deg=200.0)

    def test_bad_timestamp_is_rejected(self):
        sensor = VirtualPnPSensor(config=clean_cfg(), seed=37)
        with self.assertRaises(ValueError):
            sensor.step(float("nan"), [plate_at(1.0)], [FACING_YAW], 0.0, 0.0, muzzle_world=MUZZLE)


if __name__ == "__main__":
    unittest.main()
