"""Goal §19 / the audit's "causal centre/rotation estimator": Baseline B must survive plate switches.

A spinning ring presents a different plate every 90 degrees.  An estimator that resets on every
jump reports ~0 rad/s and degrades to Baseline A; with rotation-model association plus phase
un-shifting it recovers the true rate exactly.
"""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from evaluation.baselines import RingEkfPolicy  # noqa: E402

RADIUS = 0.3205
CENTRE = np.array([5.0, 0.0, 0.35])
MUZZLE = np.array([0.0, 0.0, 0.35])


def _most_face_on(omega: float, t: float) -> np.ndarray:
    """The plate the sensor would report: the one facing the muzzle (this causes the switch)."""

    base = omega * t
    best = None
    for i in range(4):
        angle = base + i * math.pi / 2.0
        position = CENTRE + RADIUS * np.array([math.cos(angle), math.sin(angle), 0.0])
        normal = np.array([math.cos(angle), math.sin(angle), 0.0])
        facing = float(normal @ ((MUZZLE - position) / np.linalg.norm(MUZZLE - position)))
        if best is None or facing > best[0]:
            best = (facing, position)
    return best[1]


class RingEstimatorTests(unittest.TestCase):
    def test_rate_and_centre_survive_plate_switches(self):
        for omega in (5.0, 10.0, -10.0, 20.0):
            estimator = RingEkfPolicy(ring_radius_m=RADIUS)
            estimator.reset()
            for k in range(60):
                estimator(_most_face_on(omega, k * 0.03), k * 0.03, 0.2)
            self.assertAlmostEqual(estimator.omega, omega, delta=0.5, msg=f"omega {omega}")
            self.assertIsNotNone(estimator.centre)
            np.testing.assert_allclose(estimator.centre[:2], CENTRE[:2], atol=0.05)

    def test_static_target_gives_zero_rate(self):
        estimator = RingEkfPolicy(ring_radius_m=RADIUS)
        estimator.reset()
        for k in range(40):
            estimator(_most_face_on(0.0, k * 0.03), k * 0.03, 0.2)
        self.assertAlmostEqual(estimator.omega, 0.0, delta=0.3)


if __name__ == "__main__":
    unittest.main()
