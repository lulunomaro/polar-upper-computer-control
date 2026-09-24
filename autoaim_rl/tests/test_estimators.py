"""The rotation-rate estimator has to survive the failure that killed the naive one."""

from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import numpy as np                                                          # noqa: E402

from common.estimators import LockOnRateEstimator, RotationRateEstimator     # noqa: E402
from probe_identity_rate import collect                                      # noqa: E402
from common.estimators import IdPhaseEstimator
from probe_rate_channel_options import collect_with_truth    # noqa: E402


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


class LockOnRateTest(unittest.TestCase):
    """B1's spin-rate channel: what it can do, and the one thing it structurally cannot.

    Measured 2026-09-25 (``evaluation/reports/B1_ASSOCIATION_LIMITS_20260925.md``): on a reversal-free
    twin stream the production estimator is inside 1.4-3.5 % at 0/5/10/20 rad/s -- an order of
    magnitude better than the published 11-33 %, which was measuring the twin's own spin reversals
    (``spin_flip_per_s`` defaults to 0.15/s, so ~45 % of four-second episodes reverse and the final
    estimate is *supposed* to change sign).  The second test pins the limit instead of hiding it: past
    ``spacing / (4 * dt)`` a reversal makes the aliased branch closer to the prediction and the
    estimate locks to ``spacing / dt - spin`` for good.
    """

    SPACING = math.pi / 2.0

    def _constant_spin_error(self, spin, steps=400, envs=64, seed=1):
        # the same stream scripts/probe_lock_on_limits.py scores, so the pinned numbers are its numbers
        yaw_s, _, _, t_s = collect(spin, steps, envs, seed, flip_per_s=0.0)
        estimates = []
        for t, yaw in zip(t_s, yaw_s):
            if len(t) < 4:
                continue
            est = LockOnRateEstimator()
            for tt, yy in zip(t, yaw):
                est.update(tt, yy)
            estimates.append(est.rate)
        self.assertTrue(estimates, "the twin stream produced no usable environment")
        return float(np.median(np.abs(np.array(estimates) - spin)))

    def _reversal_stream(self, spin, seconds=6.0, flip_at=2.0, camera_hz=30.0):
        dt = 1.0 / camera_hz
        est = LockOnRateEstimator()
        phase = 0.0
        after = []
        for i in range(int(seconds * camera_hz)):
            t = (i + 1) * dt
            phase += (spin if t < flip_at else -spin) * dt
            est.update(t, phase)
            if t > flip_at:
                after.append(est.rate)
        return after

    def test_constant_spin_is_recovered_from_the_twin_stream(self):
        for spin in (0.0, 5.0, 10.0, 20.0):
            error = self._constant_spin_error(spin)
            self.assertLessEqual(error, max(0.5, 0.05 * spin),
                                 f"spin {spin}: p50 error {error:.3f} is outside the 5 % budget")

    def test_a_reversal_is_followed_below_the_alias_threshold_and_lost_above_it(self):
        below = self._reversal_stream(11.0)
        self.assertLess(abs(below[-1] + 11.0), 0.5, "11 rad/s is below the threshold and must recover")
        above = self._reversal_stream(12.0)
        self.assertFalse(any(abs(v + 12.0) <= 1.2 for v in above),
                         "12 rad/s is past the threshold: the true branch is not reachable")
        alias = self.SPACING * 30.0 - 12.0
        self.assertLess(abs(above[-1] - alias), 0.5,
                        f"the estimate must settle on the alias {alias:.3f}, got {above[-1]:.3f}")

    def test_the_channel_is_finite_from_the_first_frame_and_survives_bad_input(self):
        est = LockOnRateEstimator()
        self.assertEqual(est.rate, 0.0)
        self.assertFalse(est.ready)
        est.update(0.0, 0.3)
        self.assertTrue(math.isfinite(est.rate))
        est.update(0.0, 0.3)                       # duplicate timestamp
        est.update(0.02, float("nan"))             # invalid frame
        est.update(0.03, 0.5)
        self.assertTrue(math.isfinite(est.rate))
        est.reset()
        self.assertFalse(est.ready)
        self.assertEqual(est.rate, 0.0)

    def test_plate_identity_survives_reversals_where_the_association_only_channel_does_not(self):
        """The measured reason B1 should use the tracker's armor_id (B1_ASSOCIATION_LIMITS §5).

        Reversals stay ON here: that is the regime the twin actually trains in (0.15/s) and the one the
        association-only channel cannot follow above 11.78 rad/s.  Scoring is per frame against that
        frame's true signed rate, so a reversal is scored as the sign change it is.  p90 is the
        statistic that matters -- the association channel's *median* is fine, its tail is not.
        """

        spin = 20.0
        frames = collect_with_truth(spin, 400, 64, 1)
        with_id, lock_on = [], []
        for series in frames:
            if len(series) < 4:
                continue
            id_est = IdPhaseEstimator()
            lone = LockOnRateEstimator()
            for t, yaw, index, truth in series:
                id_est.update(t, yaw, index)
                lone.update(t, yaw)
                with_id.append(abs(id_est.rate - truth))
                lock_on.append(abs(lone.rate - truth))
        self.assertGreater(len(with_id), 1000)
        with_id_p90 = float(np.percentile(np.array(with_id), 90))
        lock_on_p90 = float(np.percentile(np.array(lock_on), 90))
        self.assertLessEqual(with_id_p90, 5.0,
                             f"the id-carrying channel must stay usable at 20 rad/s, p90={with_id_p90:.2f}")
        self.assertGreater(lock_on_p90, 20.0,
                           "the association-only channel is expected to alias at 20 rad/s with "
                           f"reversals on; if this now passes, the limit moved and the docs need "
                           f"updating (p90={lock_on_p90:.2f})")


if __name__ == "__main__":
    unittest.main()
