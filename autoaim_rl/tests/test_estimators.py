"""The rotation-rate estimator has to survive the failure that killed the naive one."""

from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.estimators import RotationRateEstimator  # noqa: E402


class RotationRateTest(unittest.TestCase):
    def test_static_target_reads_zero(self):
        est = RotationRateEstimator()
        for k in range(12):
            est.update(k * 0.03, 0.4)
        self.assertAlmostEqual(est.rate, 0.0, places=6)

    def test_constant_spin_is_recovered(self):
        est = RotationRateEstimator()
        omega = 10.0
        for k in range(12):
            t = k * 0.03
            est.update(t, (omega * t) % (2 * math.pi))
        self.assertAlmostEqual(est.rate, omega, delta=0.2)

    def test_one_misassociated_plate_does_not_flip_the_estimate(self):
        """A single sample on the wrong plate shifts the phase by ~pi/2 (the plate spacing)."""

        est = RotationRateEstimator()
        omega = 8.0
        for k in range(12):
            t = k * 0.03
            phase = (omega * t) % (2 * math.pi)
            if k == 6:
                phase = (phase + math.pi / 2.0) % (2 * math.pi)
            est.update(t, phase)
        self.assertGreater(est.rate, 0.7 * omega)
        self.assertLess(est.rate, 1.3 * omega)

    def test_not_ready_before_min_samples(self):
        est = RotationRateEstimator(min_samples=4)
        for k in range(3):
            est.update(k * 0.03, 1.0)
        self.assertFalse(est.ready)
        self.assertEqual(est.rate, 0.0)

    def test_rate_is_clamped_and_reset_clears(self):
        est = RotationRateEstimator(max_rate_rad_s=15.0)
        for k in range(12):
            est.update(k * 0.01, 100.0 * k * 0.01)
        self.assertLessEqual(abs(est.rate), 15.0)
        est.reset()
        self.assertEqual(est.rate, 0.0)
        self.assertFalse(est.ready)

    def test_rejects_non_finite_input(self):
        est = RotationRateEstimator()
        for k in range(12):
            est.update(k * 0.03, float("nan") if k == 5 else 0.1 * k)
        self.assertTrue(math.isfinite(est.rate))


if __name__ == "__main__":
    unittest.main()
