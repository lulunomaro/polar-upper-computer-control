"""B1 is feasible without privileged input: a phase-locked associator recovers the spin (goal section 3).

The regime-selector report showed a rate derived from the observation's sin/cos(armor_yaw) carries no
information about the true spin, and inferred that plate identity was the missing ingredient.  Measured
with scripts/probe_identity_rate.py on the same twin frame stream (64 envs x 400 steps, 30 Hz camera):

    true spin   naive p50 err   position+identity p50 err   no-identity continuity p50 err
        0           0.004              0.000                        0.003
        5           4.999              1.203                        1.676
       10          10.003              2.654                        3.297
       20          20.006              5.739                        2.114   (median 19.70, i.e. 1.5 %)

So the naive estimate is useless at every spin (its error equals the spin, reproducing the earlier
finding), while a phase-locked associator over the reported facings -- which needs NO plate identity --
stays informative.  That is what de-risks the observation-channel work: the channel is constructible from
data the robot already has, with an expected error of 11-33 %, which is coarse but separates 0/5/10/20.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(ROOT / "scripts"))

from probe_identity_rate import associate_continuity                  # noqa: E402


def test_the_associator_recovers_a_fast_spin_from_wrapped_angles():
    """Angles reported modulo the 90 deg armour spacing, sampled at 30 Hz, spin 20 rad/s."""

    rate = 20.0
    dt = 1.0 / 30.0
    t = np.arange(0.0, 1.5, dt)
    truth = rate * t
    # what the detector reports: the facing of whichever plate it saw, i.e. the true phase modulo 90 deg
    reported = np.mod(truth, math.pi / 2.0)
    estimate = associate_continuity(t, reported)
    assert abs(estimate - rate) < 0.35 * rate, estimate


def test_it_beats_the_naive_difference_on_a_fast_spin():
    rate = 20.0
    dt = 1.0 / 30.0
    t = np.arange(0.0, 1.5, dt)
    reported = np.mod(rate * t, math.pi / 2.0)
    # the naive route: unwrap the reported angle directly, which never leaves one quarter turn
    naive = np.polyfit(t, np.unwrap(reported), 1)[0]
    estimate = associate_continuity(t, reported)
    assert abs(naive) < 1.0, naive                    # it cannot see the spin at all
    assert abs(estimate - rate) < abs(naive - rate) / 5.0


def test_it_handles_a_stationary_ring_without_inventing_motion():
    dt = 1.0 / 30.0
    t = np.arange(0.0, 1.5, dt)
    estimate = associate_continuity(t, np.zeros_like(t))
    assert abs(estimate) < 0.2, estimate


def test_too_few_samples_yield_nan_rather_than_a_number():
    assert math.isnan(associate_continuity([0.0, 0.1], [0.0, 0.1]))