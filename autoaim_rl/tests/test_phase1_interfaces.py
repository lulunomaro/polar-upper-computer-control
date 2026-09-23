"""Phase 1 acceptance: interfaces, observation builder, transforms (goal §2/§3/§33)."""

from __future__ import annotations

import inspect
import math
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]          # .../autoaim_rl
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.interfaces import (  # noqa: E402
    GimbalObservation, HitPointAction, PnPObservation, ShooterObservation)
from common.observations.builder import (  # noqa: E402
    OBS_DIM, OBS_FIELDS, ObservationBuilder, ObsNormalization)
from common import transforms as tf  # noqa: E402


def _pnp(now: float = 1.0, **kw) -> PnPObservation:
    base = dict(timestamp=now, target_valid=True, target_id=1, armor_id=0,
                x=4.0, y=0.5, z=0.35, armor_yaw=0.0, confidence=0.8)
    base.update(kw)
    return PnPObservation(**base)


def _gimbal(**kw) -> GimbalObservation:
    base = dict(timestamp=1.0, yaw=0.05, pitch=-0.02, yaw_velocity=0.1, pitch_velocity=-0.05,
                imu_yaw_rate=0.1, imu_pitch_rate=-0.05)
    base.update(kw)
    return GimbalObservation(**base)


class InterfaceTests(unittest.TestCase):
    def test_hit_point_action_round_trip_and_clamp(self):
        a = HitPointAction.from_vector([0.1, -0.2, 0.3, 1.5])
        self.assertEqual(a.to_vector().tolist(), [0.1, -0.2, 0.3, 1.5])
        self.assertTrue(a.fire)
        cl = a.clamped(0.25)
        self.assertEqual([cl.dx, cl.dy, cl.dz], [0.1, -0.2, 0.25])
        np.testing.assert_allclose(cl.hit_point(np.array([1.0, 2.0, 3.0])), [1.1, 1.8, 3.25])
        with self.assertRaises(ValueError):
            HitPointAction.from_vector([0.0, 0.0, float("nan"), 0.0])
        with self.assertRaises(ValueError):
            HitPointAction.from_vector([0.0, 0.0, 0.0])

    def test_pnp_observation_age_and_usability(self):
        p = _pnp(timestamp=1.0)
        self.assertAlmostEqual(p.age(1.15), 0.15, places=12)
        self.assertAlmostEqual(p.age(0.9), 0.0, places=12)      # future stamps clamp to 0
        self.assertTrue(p.is_usable(1.1, 0.2))
        self.assertFalse(p.is_usable(1.5, 0.2))                 # too old
        self.assertFalse(_pnp(target_valid=False).is_usable(1.0, 0.2))
        self.assertFalse(_pnp(x=float("nan")).is_usable(1.0, 0.2))

    def test_shooter_observation_guard(self):
        self.assertTrue(ShooterObservation(25.0, 0.01).is_usable())
        self.assertFalse(ShooterObservation(0.0, 0.01).is_usable())
        self.assertFalse(ShooterObservation(25.0, 0.01, can_fire=False).is_usable())

    def test_gimbal_observation_finiteness(self):
        self.assertTrue(_gimbal().is_finite())
        self.assertFalse(_gimbal(pitch=float("inf")).is_finite())


class ObservationBuilderTests(unittest.TestCase):
    def test_layout_and_field_list(self):
        b = ObservationBuilder()
        self.assertEqual(b.obs_dim, OBS_DIM)
        self.assertEqual(len(b.field_names), OBS_DIM)
        self.assertEqual(list(OBS_FIELDS)[:3], ["target_x", "target_y", "target_z"])

    def test_build_places_values_where_the_spec_says(self):
        b = ObservationBuilder()
        obs = b.build(_pnp(), _gimbal(), ShooterObservation(25.0, 0.01), now=1.0, dt=0.01,
                      previous_action=[0.0, 0.0, 0.0, -1.0])
        self.assertEqual(obs.shape, (OBS_DIM,))
        idx = {name: i for i, name in enumerate(b.field_names)}
        self.assertAlmostEqual(obs[idx["target_x"]], 4.0 / 10.0, places=9)
        self.assertAlmostEqual(obs[idx["target_y"]], 0.5 / 10.0, places=9)
        self.assertAlmostEqual(obs[idx["sin_armor_yaw"]], 0.0, places=9)
        self.assertAlmostEqual(obs[idx["cos_armor_yaw"]], 1.0, places=9)
        self.assertAlmostEqual(obs[idx["confidence"]], 0.8, places=9)
        self.assertAlmostEqual(obs[idx["target_valid"]], 1.0, places=9)
        self.assertAlmostEqual(obs[idx["gimbal_yaw"]], 0.05 / math.pi, places=9)
        self.assertAlmostEqual(obs[idx["bullet_speed"]], 25.0 / 30.0, places=9)
        self.assertAlmostEqual(obs[idx["dt"]], 1.0, places=9)
        self.assertEqual(obs[-1], -1.0)                       # previous fire logit

    def test_forbidden_quantities_are_not_inputs(self):
        """Goal §3: no target velocity / omega / spin centre may enter the actor's observation."""

        params = set(inspect.signature(ObservationBuilder.build).parameters)
        for banned in ("velocity", "target_vx", "target_vy", "omega", "spin_center", "phase"):
            self.assertNotIn(banned, params)
        for banned in ("target_vx", "target_vy", "target_vz", "target_omega", "true_spin_center",
                       "true_armor_phase"):
            self.assertNotIn(banned, OBS_FIELDS)

    def test_stale_or_invalid_measurement_is_flagged_and_age_is_clamped(self):
        b = ObservationBuilder()
        idx = {name: i for i, name in enumerate(b.field_names)}
        stale = b.build(_pnp(timestamp=0.0), _gimbal(), ShooterObservation(25.0, 0.01),
                        now=1.0, dt=0.01, previous_action=[0, 0, 0, 0])
        self.assertEqual(stale[idx["target_valid"]], 0.0)
        self.assertAlmostEqual(stale[idx["measurement_age"]], b.max_measurement_age_s
                               / b.norm.age_scale_s, places=9)
        fresh = b.build(_pnp(timestamp=0.95), _gimbal(), ShooterObservation(25.0, 0.01),
                        now=1.0, dt=0.01, previous_action=[0, 0, 0, 0])
        self.assertEqual(fresh[idx["target_valid"]], 1.0)

    def test_bad_inputs_raise_instead_of_emitting_nan(self):
        b = ObservationBuilder()
        with self.assertRaises(ValueError):
            b.build(_pnp(), _gimbal(yaw=float("nan")), ShooterObservation(25.0, 0.01), 1.0, 0.01,
                    [0, 0, 0, 0])
        with self.assertRaises(ValueError):
            b.build(_pnp(), _gimbal(), ShooterObservation(25.0, 0.01), 1.0, 0.0, [0, 0, 0, 0])
        with self.assertRaises(ValueError):
            b.build(_pnp(), _gimbal(), ShooterObservation(25.0, 0.01), 1.0, 0.01, [0, 0, 0])

    def test_metadata_round_trip_is_the_deployment_contract(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "obs.json"
            b = ObservationBuilder(ObsNormalization(pos_scale_m=8.0), max_measurement_age_s=0.18)
            b.save(path)
            loaded = ObservationBuilder.load(path)
            self.assertEqual(loaded.obs_dim, b.obs_dim)
            self.assertEqual(loaded.norm.pos_scale_m, 8.0)
            self.assertAlmostEqual(loaded.max_measurement_age_s, 0.18, places=12)
            # a layout change must be refused, not silently accepted
            import json
            data = json.loads(path.read_text(encoding="utf8"))
            data["obs_fields"] = list(data["obs_fields"])[:-1]
            path.write_text(json.dumps(data), encoding="utf8")
            with self.assertRaises(ValueError):
                ObservationBuilder.load(path)

    def test_normalization_must_be_positive_and_finite(self):
        for bad in ({"pos_scale_m": 0.0}, {"rate_scale_rad_s": float("nan")},
                    {"clip": -1.0}):
            with self.assertRaises(ValueError, msg=str(bad)):
                ObsNormalization(**bad)


class TransformTests(unittest.TestCase):
    def test_yaw_pitch_direction_round_trip(self):
        for yaw, pitch in ((0.0, 0.0), (0.3, -0.2), (-1.1, 0.5), (2.9, 0.0)):
            d = tf.yaw_pitch_to_direction(yaw, pitch)
            y2, p2 = tf.direction_to_yaw_pitch(d)
            self.assertAlmostEqual(y2, yaw, places=9)
            self.assertAlmostEqual(p2, pitch, places=9)
        self.assertAlmostEqual(tf.yaw_pitch_to_direction(0.0, 0.0).tolist()[0], 1.0, places=12)
        # yaw positive is to the LEFT
        self.assertGreater(tf.yaw_pitch_to_direction(math.radians(90), 0.0)[1], 0.99)
        # pitch positive is UP
        self.assertGreater(tf.yaw_pitch_to_direction(0.0, 0.5)[2], 0.0)

    def test_euler_matrix_round_trip_and_orthonormality(self):
        for yaw, pitch, roll in ((0.2, -0.1, 0.05), (-1.0, 0.4, -0.3), (0.0, 0.0, 0.0)):
            m = tf.euler_zyx_to_matrix(yaw, pitch, roll)
            np.testing.assert_allclose(m @ m.T, np.eye(3), atol=1e-12)
            self.assertAlmostEqual(float(np.linalg.det(m)), 1.0, places=12)
            y2, p2, r2 = tf.matrix_to_euler_zyx(m)
            self.assertAlmostEqual(y2, yaw, places=9)
            self.assertAlmostEqual(p2, pitch, places=9)
            self.assertAlmostEqual(r2, roll, places=9)

    def test_quaternion_orders_agree_and_are_explicit(self):
        yaw = 0.7
        m_expected = tf.euler_zyx_to_matrix(yaw, 0.0, 0.0)
        w = math.cos(yaw / 2)
        z = math.sin(yaw / 2)
        np.testing.assert_allclose(tf.quat_wxyz_to_matrix((w, 0.0, 0.0, z)), m_expected, atol=1e-12)
        np.testing.assert_allclose(tf.quat_xyzw_to_matrix((0.0, 0.0, z, w)), m_expected, atol=1e-12)
        with self.assertRaises(ValueError):
            tf.quat_wxyz_to_matrix((0.0, 0.0, 0.0, 0.0))

    def test_camera_mount_rotation_meaning(self):
        r = tf.camera_to_bore()
        np.testing.assert_allclose(r @ r.T, np.eye(3), atol=1e-12)
        np.testing.assert_allclose(r @ np.array([0.0, 0.0, 1.0]), [1.0, 0.0, 0.0])   # fwd -> fwd
        np.testing.assert_allclose(r @ np.array([1.0, 0.0, 0.0]), [0.0, -1.0, 0.0])  # right -> -left
        np.testing.assert_allclose(r @ np.array([0.0, 1.0, 0.0]), [0.0, 0.0, -1.0])  # down -> -up
        np.testing.assert_allclose(tf.bore_to_camera() @ r, np.eye(3), atol=1e-12)

    def test_world_to_yaw_frame(self):
        np.testing.assert_allclose(tf.world_to_yaw(0.0), np.eye(3), atol=1e-12)
        # bore yawed left by 0.3 rad -> a target straight ahead appears to the RIGHT (negative az)
        v = tf.world_to_yaw(0.3) @ np.array([1.0, 0.0, 0.0])
        self.assertLess(v[1], 0.0)
        self.assertAlmostEqual(math.atan2(v[1], v[0]), -0.3, places=9)


if __name__ == "__main__":
    unittest.main()
