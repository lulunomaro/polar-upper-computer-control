"""The rotation-rate estimator has to survive the failure that killed the naive one."""

from __future__ import annotations

import math
from pathlib import Path
import statistics
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import numpy as np                                                          # noqa: E402

from common.estimators import LockOnRateEstimator, RotationRateEstimator     # noqa: E402
from probe_identity_rate import collect                                      # noqa: E402
from common.estimators import BatchedIdPhaseEstimator, IdPhaseEstimator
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

def _ring_stream(spin: float, frames: int = 60, dt: float = 1.0 / 30.0):
    """(t, armor_yaw, index) for a ring whose phase advances by ``spin * dt`` per frame.

    The detector reports the plate's normal and which plate it is, so ``armor_yaw = theta + index * spacing``;
    the ring phase the id channel wants is ``armor_yaw - index * spacing``.
    """

    spacing = math.pi / 2.0
    theta = 0.0
    out = []
    for k in range(frames):
        theta += spin * dt
        index = int(theta // spacing) % 4
        out.append((k * dt, theta + index * spacing, index))
    return out


def test_the_id_phase_channel_tracks_a_fast_ring_where_the_plain_estimator_folds():
    """The mechanism behind evaluation/reports/rate_channel_options.json (measured there per frame against
    the true rate: plain p50 |error| 5.1 / 10.1 / 19.9 rad/s at spin 5 / 10 / 20, id 0.16 everywhere).

    The plain estimator unwraps every sample into +-pi of the *newest* one, so a ten-frame window at 30 Hz
    spans more than a turn above ~5 rad/s and the fit folds.  The id-carrying phase has no such ambiguity.
    """

    for spin in (5.0, 10.0, 20.0):
        plain, ident = RotationRateEstimator(), IdPhaseEstimator()
        err_plain, err_id = [], []
        for k, (t, armor_yaw, index) in enumerate(_ring_stream(spin)):
            p_rate = plain.update(t, armor_yaw)
            i_rate = ident.update(t, armor_yaw, index)
            if k >= 12:
                err_plain.append(abs(p_rate - spin))
                err_id.append(abs(i_rate - spin))
        assert statistics.median(err_id) < 0.05, (spin, statistics.median(err_id))
        assert statistics.median(err_plain) > 1.0, (spin, statistics.median(err_plain))


def test_the_id_channel_follows_a_reversal():
    """A reversal is a sign change, not an alias: the association-only channel is documented to lock onto a
    wrong branch above spacing / (4 dt) = 11.78 rad/s (B1_ASSOCIATION_LIMITS_20260925.md), the id channel is
    not."""

    ident = IdPhaseEstimator()
    stream = _ring_stream(20.0, frames=24) +         [(t + 24.0 / 30.0, yaw, index) for t, yaw, index in _ring_stream(-20.0, frames=24)]
    rates = [ident.update(t, yaw, index) for t, yaw, index in stream]
    tail = rates[-8:]
    assert all(rate < -10.0 for rate in tail), tail


def test_the_batched_id_estimator_matches_the_scalar_one():
    """The twin needs the id channel per environment (thousands of them); it has to read the same number the
    deployment bridge's scalar `IdPhaseEstimator` does, or the regime gate becomes a third opinion."""

    import torch

    for spin in (0.0, 5.0, 17.0):
        stream = _ring_stream(spin, frames=40)
        scalar = IdPhaseEstimator()
        batched = BatchedIdPhaseEstimator(num_envs=1, device="cpu")
        for t, armor_yaw, index in stream:
            scalar_rate = scalar.update(t, armor_yaw, index)
            torch_t = torch.tensor([t])
            batched_rate = float(batched.update(torch_t,
                                               torch.tensor([armor_yaw]),
                                               torch.tensor([index]))[0])
            assert abs(batched_rate - scalar_rate) < 1e-4, (spin, t, batched_rate, scalar_rate)
