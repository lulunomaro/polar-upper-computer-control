#!/usr/bin/env python3
"""Packet contract tests; no ROS node, publishers, USB bridge, or motors are started."""
import math
import os
import unittest
from types import SimpleNamespace

os.environ["ROS_DOMAIN_ID"] = "43"
from vision_preview import snapshot_data


class PacketTest(unittest.TestCase):
    def sample(self, **overrides):
        values = dict(yaw=0.0, pitch=0.0, roll=0.0, gyro=[0.1, 0.2, 0.3],
                      gyro_timestamp_quarter_us=1234)
        values.update(overrides)
        return SimpleNamespace(**values)

    def test_body_xyz_gyro_order_and_timestamp(self):
        data = snapshot_data(self.sample())
        self.assertEqual(data, [0.0, 0.0, 0.0, 1.0, 0.1, 0.2, 0.3, 1234.0])

    def test_yaw_quaternion_matches_z_rotation(self):
        data = snapshot_data(self.sample(yaw=math.pi / 2))
        self.assertAlmostEqual(data[2], math.sqrt(0.5))
        self.assertAlmostEqual(data[3], math.sqrt(0.5))

    def test_nonfinite_attitude_or_gyro_is_not_published(self):
        self.assertIsNone(snapshot_data(self.sample(pitch=float("nan"))))
        self.assertIsNone(snapshot_data(self.sample(gyro=[0.0, float("inf"), 0.0])))


if __name__ == "__main__":
    unittest.main()
