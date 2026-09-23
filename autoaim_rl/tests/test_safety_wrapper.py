"""Goal §24: every policy output must pass a total, testable safety filter."""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from deployment.safety import SafetyLimits, SafetyWrapper  # noqa: E402


class SafetyWrapperTests(unittest.TestCase):
    def setUp(self):
        self.wrapper = SafetyWrapper()

    def test_non_finite_action_is_rejected_and_raises_fallback(self):
        for bad in ([0.1, float("nan"), 0.0, 1.0], [0.0, 0.0, float("inf"), 0.0], [0.0, 0.0, 0.0]):
            action, info = self.wrapper.filter_action(bad)
            self.assertTrue(info["fallback"], bad)
            self.assertTrue(np.allclose(action, 0.0))

    def test_hit_point_correction_is_clamped(self):
        action, info = self.wrapper.filter_action([1.2, -0.9, 0.5, 1.0])
        self.assertTrue(info["clamped"])
        self.assertLessEqual(abs(action[0]), self.wrapper.limits.max_hit_correction_m + 1e-9)
        self.assertEqual(action[3], 1.0)          # the trigger channel passes through

    def test_reference_is_velocity_and_acceleration_limited(self):
        yaw_ref, pitch_ref = self.wrapper.filter_reference(3.0, 1.0, 0.01)
        self.assertLessEqual(abs(yaw_ref), self.wrapper.limits.max_ref_velocity_rad_s[0] * 0.01 + 2e-2)
        self.assertLessEqual(pitch_ref, self.wrapper.limits.pitch_limits_rad[1] + 1e-9)

    def test_reference_keeps_the_pitch_inside_travel(self):
        for _ in range(200):
            _, pitch = self.wrapper.filter_reference(0.0, 5.0, 0.01)
        self.assertLessEqual(pitch, self.wrapper.limits.pitch_limits_rad[1] + 1e-9)

    def test_non_finite_reference_holds_the_last_good_one(self):
        self.wrapper.filter_reference(0.2, 0.1, 0.01)
        held = self.wrapper.filter_reference(float("nan"), 0.0, 0.01)
        self.assertAlmostEqual(held[0], self.wrapper.state.yaw_ref, places=12)

    def test_fire_permission_needs_tracking_freshness_and_alignment(self):
        self.assertFalse(self.wrapper.filter_fire(True, 0.01, tracking=False, fresh=True,
                                                  aim_error_deg=0.5))
        self.assertFalse(self.wrapper.filter_fire(True, 0.01, tracking=True, fresh=False,
                                                  aim_error_deg=0.5))
        self.assertFalse(self.wrapper.filter_fire(True, 0.01, tracking=True, fresh=True,
                                                  aim_error_deg=9.0))
        self.assertFalse(self.wrapper.filter_fire(True, 0.01, tracking=True, fresh=True,
                                                  aim_error_deg=float("nan")))
        self.assertTrue(self.wrapper.filter_fire(True, 0.01, tracking=True, fresh=True,
                                                 aim_error_deg=0.5))
        # the cooldown then blocks the next request
        self.assertFalse(self.wrapper.filter_fire(True, 0.01, tracking=True, fresh=True,
                                                  aim_error_deg=0.0))
        for _ in range(15):
            self.wrapper.filter_fire(False, 0.01, tracking=True, fresh=True, aim_error_deg=0.0)
        self.assertTrue(self.wrapper.filter_fire(True, 0.01, tracking=True, fresh=True,
                                                 aim_error_deg=0.0))

    def test_custom_limits_are_respected(self):
        wrapper = SafetyWrapper(SafetyLimits(max_hit_correction_m=0.1))
        action, info = wrapper.filter_action([0.5, 0.0, 0.0, 1.0])
        self.assertAlmostEqual(action[0], 0.1, places=9)
        self.assertTrue(info["clamped"])


if __name__ == "__main__":
    unittest.main()
