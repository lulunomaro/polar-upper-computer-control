import math
import unittest
from model import Calibration, SERIAL, encoder_delta, zero_request


class ManualCalibrationTest(unittest.TestCase):
    def setUp(self):
        self.time = 10.0
        self.c = Calibration(lambda: self.time)
        self.pose(4096, 2048)
        self.c.action("center", self.c.revision)

    def pose(self, yaw, pitch):
        for _ in range(45):
            self.time += 0.01
            self.c.board = (self.time, True, SERIAL)
            self.c.controller = (self.time, False, False)
            self.c.commands = (self.time, True)
            for name, ecd in (("yaw", yaw), ("pitch", pitch)):
                self.c.motor(name, ecd, ecd * 2 * math.pi / 8192 - math.pi, True)

    def record(self, direction, yaw, pitch):
        self.pose(4096, 2048)
        self.c.action("begin", self.c.revision, direction, 10)
        self.pose(yaw, pitch)
        self.c.action("finish", self.c.revision)

    def test_encoder_wrap_is_small_and_signed(self):
        self.assertAlmostEqual(encoder_delta(16, 8176), 32 * 360 / 8192)
        self.assertAlmostEqual(encoder_delta(8176, 16), -32 * 360 / 8192)

    def test_disabled_nan_marker_is_not_confused_with_finite_drive_or_infinity(self):
        self.assertTrue(zero_request(float("nan")))
        self.assertTrue(zero_request(0.0))
        self.assertFalse(zero_request(0.001))
        self.assertFalse(zero_request(float("inf")))

    def test_inverted_encoder_directions_export_bounds_without_arming(self):
        self.record("left", 4330, 2048)
        self.record("right", 3862, 2048)
        self.record("up", 4096, 1814)
        self.record("down", 4096, 2282)
        p = self.c.proposal()
        self.assertEqual(p["encoder_physical_signs"], {"yaw": -1, "pitch": -1})
        params = p["controller_parameters"]
        self.assertLess(params["yaw_lower_limit"], 0)
        self.assertGreater(params["yaw_upper_limit"], 0)
        self.assertFalse(params["enable_output"])
        self.assertEqual(params["yaw_output_sign"], 0)
        self.assertFalse(p["motor_drive_direction_verified"])

    def test_same_side_endpoints_are_rejected(self):
        self.record("left", 4330, 2048)
        self.pose(4096, 2048)
        self.c.action("begin", self.c.revision, "right", 10)
        self.pose(4390, 2048)
        with self.assertRaisesRegex(ValueError, "同一侧"):
            self.c.action("finish", self.c.revision)

    def test_stale_feedback_cancels_gesture_and_retains_points(self):
        self.record("left", 4330, 2048)
        self.pose(4096, 2048)
        self.c.action("begin", self.c.revision, "right", 10)
        self.time += 0.6
        status = self.c.status()
        self.assertFalse(status["ready"])
        self.assertIsNone(status["active"])
        self.assertIn("left", self.c.points)

    def test_output_enabled_even_without_torque_blocks_capture(self):
        self.c.controller = (self.time, True, False)
        with self.assertRaisesRegex(ValueError, "输出"):
            self.c.action("begin", self.c.revision, "left", 10)

    def test_wrong_board_blocks_capture(self):
        self.c.board = (self.time, True, "other-board")
        with self.assertRaisesRegex(ValueError, "身份"):
            self.c.action("begin", self.c.revision, "left", 10)

    def test_other_axis_motion_rejects_endpoint(self):
        self.c.action("begin", self.c.revision, "up", 10)
        self.pose(4300, 2282)
        with self.assertRaisesRegex(ValueError, "另一轴"):
            self.c.action("finish", self.c.revision)

    def test_duplicate_actions_and_unstable_samples_rejected(self):
        revision = self.c.revision
        self.c.action("begin", revision, "left", 10)
        with self.assertRaisesRegex(ValueError, "页面状态"):
            self.c.action("begin", revision, "left", 10)
        self.time += 0.01
        self.c.motor("yaw", 4330, 0.0, True)
        with self.assertRaisesRegex(ValueError, "放稳"):
            self.c.action("finish", self.c.revision)

    def test_no_partial_save_and_no_reuse_after_remount(self):
        with self.assertRaisesRegex(ValueError, "四个端点"):
            self.c.proposal()
        with self.assertRaises(ValueError):
            self.c.restore({"board_serial": "old-board"})


if __name__ == "__main__":
    unittest.main()
