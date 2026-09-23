"""Phase 2 acceptance: the ballistic solver (goal §8).

The solver is checked against an **independent** integrator written here with a different method
(RK4, different step) -- goal §15 forbids validating a projectile model with itself.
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

from ballistic.solver import BallisticSolver  # noqa: E402


def fly_rk4(v0, yaw, pitch, gravity, range_m, muzzle=None, drag=0.0, dt=1.0e-5):
    """Independent verification trajectory: RK4 in the vertical plane."""

    m = np.zeros(3) if muzzle is None else np.asarray(muzzle, dtype=np.float64)
    x = z = 0.0
    vx = v0 * math.cos(pitch)
    vz = v0 * math.sin(pitch)
    t = 0.0
    while t < 5.0 and x < range_m - 1e-9:
        speed = math.hypot(vx, vz)
        k1 = np.array([vx, vz, -drag * speed * vx, -gravity - drag * speed * vz])
        s1 = k1 * dt
        speed2 = math.hypot(vx + 0.5 * s1[2], vz + 0.5 * s1[3])
        k2 = np.array([vx + 0.5 * s1[2], vz + 0.5 * s1[3],
                       -drag * speed2 * (vx + 0.5 * s1[2]),
                       -gravity - drag * speed2 * (vz + 0.5 * s1[3])])
        s2 = k2 * dt
        speed3 = math.hypot(vx + 0.5 * s2[2], vz + 0.5 * s2[3])
        k3 = np.array([vx + 0.5 * s2[2], vz + 0.5 * s2[3],
                       -drag * speed3 * (vx + 0.5 * s2[2]),
                       -gravity - drag * speed3 * (vz + 0.5 * s2[3])])
        s3 = k3 * dt
        speed4 = math.hypot(vx + s3[2], vz + s3[3])
        k4 = np.array([vx + s3[2], vz + s3[3], -drag * speed4 * (vx + s3[2]),
                       -gravity - drag * speed4 * (vz + s3[3])])
        step = dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)
        x_prev, z_prev = x, z
        x += step[0]
        z += step[1]
        vx += step[2]
        vz += step[3]
        t += dt
        if x >= range_m:
            frac = (range_m - x_prev) / max(x - x_prev, 1e-12)
            return m[1], m[2] + z_prev + frac * (z - z_prev), t - dt + frac * dt
    return m[1], m[2] + z, t


# A realistic set-up: the muzzle is at firing height, the plates are at the same height, so the
# only elevation the solver has to produce is the drop compensation.  Pure-geometry tests disable
# the barrel offset so that the verification integrator starts exactly where the solver thinks it
# does; the offset itself has its own test below.
MUZZLE = np.array([0.0, 0.0, 0.35])
FIRE_HEIGHT = 0.35


class BallisticSolverTests(unittest.TestCase):
    def setUp(self):
        self.solver = BallisticSolver(muzzle_offset_m=0.0)

    def _solve(self, target, speed=25.0, solver=None):
        return (solver or self.solver).solve(target, speed, muzzle_position=MUZZLE)

    def test_horizontal_target_is_actually_hit(self):
        for rho in (1.0, 3.0, 5.0, 10.0):
            target = np.array([rho, 0.0, FIRE_HEIGHT])
            sol = self._solve(target)
            self.assertTrue(sol.valid, sol.reason)
            _, z, _ = fly_rk4(25.0, sol.yaw, sol.pitch, self.solver.gravity, rho, muzzle=MUZZLE)
            self.assertLess(abs(z - target[2]), 0.005, f"range {rho}: z={z}")

    def test_pitch_grows_with_distance_and_height(self):
        pitches = [self._solve([r, 0.0, FIRE_HEIGHT]).pitch for r in (1.0, 3.0, 5.0, 10.0)]
        for a, b in zip(pitches, pitches[1:]):
            self.assertLess(a, b)
        low = self._solve([5.0, 0.0, FIRE_HEIGHT]).pitch
        high = self._solve([5.0, 0.0, FIRE_HEIGHT + 1.5]).pitch
        self.assertGreater(high, low)

    def test_higher_bullet_speed_needs_less_pitch(self):
        slow = self._solve([6.0, 0.0, FIRE_HEIGHT], 18.0).pitch
        fast = self._solve([6.0, 0.0, FIRE_HEIGHT], 30.0).pitch
        self.assertGreater(slow, fast)
        for v in (18.0, 25.0, 30.0):
            sol = self._solve([6.0, 0.0, FIRE_HEIGHT], v)
            self.assertTrue(sol.valid, (v, sol.reason))
            _, z, _ = fly_rk4(v, sol.yaw, sol.pitch, self.solver.gravity, 6.0, muzzle=MUZZLE)
            self.assertLess(abs(z - FIRE_HEIGHT), 0.01, v)

    def test_point_blank_target_is_valid(self):
        sol = self._solve([0.4, 0.0, FIRE_HEIGHT])
        self.assertTrue(sol.valid, sol.reason)
        self.assertLess(abs(sol.pitch), math.radians(3.0))
        self.assertGreater(sol.flight_time, 0.0)

    def test_very_low_bullet_speed_on_a_far_target_is_rejected(self):
        sol = self._solve([18.0, 0.0, FIRE_HEIGHT], 8.0)
        self.assertFalse(sol.valid)
        self.assertEqual(sol.reason, "unreachable_at_this_speed")

    def test_out_of_range_and_too_close_are_rejected(self):
        self.assertEqual(self._solve([25.0, 0.0, FIRE_HEIGHT]).reason, "out_of_range")
        self.assertEqual(self._solve([0.1, 0.0, FIRE_HEIGHT]).reason, "too_close")

    def test_yaw_points_left_for_a_target_on_the_left(self):
        sol = self._solve([5.0, 2.0, FIRE_HEIGHT])
        self.assertTrue(sol.valid)
        self.assertGreater(sol.yaw, 0.0)
        self.assertAlmostEqual(sol.yaw, math.atan2(2.0, 5.0), places=2)

    def test_muzzle_offset_is_accounted_for(self):
        long_barrel = BallisticSolver(muzzle_offset_m=0.20, polish=True)
        sol = long_barrel.solve([5.0, 0.0, FIRE_HEIGHT], 25.0, muzzle_position=MUZZLE)
        self.assertTrue(sol.valid, sol.reason)
        muzzle = MUZZLE + 0.20 * np.array([math.cos(sol.pitch), 0.0, math.sin(sol.pitch)])
        # the target sits 5 m from the *base*; from the offset muzzle it is 0.2 m closer
        rho_from_muzzle = math.hypot(5.0 - muzzle[0], 0.0 - muzzle[1])
        _, z, _ = fly_rk4(25.0, sol.yaw, sol.pitch, long_barrel.gravity, rho_from_muzzle,
                          muzzle=muzzle)
        self.assertLess(abs(z - FIRE_HEIGHT), 0.01, f"z={z}")

    def test_polish_agrees_with_the_closed_form_when_drag_is_zero(self):
        plain = BallisticSolver(muzzle_offset_m=0.0)
        polished = BallisticSolver(muzzle_offset_m=0.0, polish=True)
        for target in ([3.0, 0.0, FIRE_HEIGHT], [6.0, 1.0, FIRE_HEIGHT + 0.5],
                       [12.0, -2.0, FIRE_HEIGHT]):
            a = plain.solve(target, 25.0, muzzle_position=MUZZLE)
            b = polished.solve(target, 25.0, muzzle_position=MUZZLE)
            self.assertTrue(a.valid and b.valid)
            self.assertLess(abs(a.pitch - b.pitch), 2.0e-3, target)
            self.assertLess(abs(a.flight_time - b.flight_time), 5.0e-3, target)

    def test_drag_needs_more_pitch_and_still_hits(self):
        dragging = BallisticSolver(drag_per_s=0.25, muzzle_offset_m=0.0)   # polish implied
        plain = BallisticSolver(muzzle_offset_m=0.0)
        t = [6.0, 0.0, FIRE_HEIGHT]
        self.assertGreater(self._solve(t, solver=dragging).pitch, self._solve(t).pitch)
        sol = self._solve(t, solver=dragging)
        _, z, _ = fly_rk4(25.0, sol.yaw, sol.pitch, dragging.gravity, 6.0, muzzle=MUZZLE,
                          drag=0.25)
        self.assertLess(abs(z - FIRE_HEIGHT), 0.02, f"z={z}")

    def test_pitch_limit_and_bad_inputs(self):
        steep = BallisticSolver(muzzle_offset_m=0.0, max_pitch_rad=0.02)
        self.assertEqual(self._solve([10.0, 0.0, FIRE_HEIGHT + 5.0], solver=steep).reason,
                         "pitch_limit")
        self.assertEqual(self._solve([float("nan"), 0.0, FIRE_HEIGHT]).reason, "non_finite_input")
        self.assertEqual(self._solve([5.0, 0.0, FIRE_HEIGHT], 0.0).reason, "bad_bullet_speed")
        with self.assertRaises(ValueError):
            BallisticSolver(gravity=-1.0)
        with self.assertRaises(ValueError):
            BallisticSolver(min_range_m=5.0, max_range_m=1.0)

    def test_impact_point_is_where_the_shot_crosses(self):
        target = np.array([6.0, 1.5, FIRE_HEIGHT])
        sol = self._solve(target)
        self.assertTrue(sol.valid)
        self.assertIsNotNone(sol.impact_point)
        self.assertLess(float(np.linalg.norm(sol.impact_point - target)), 0.02)


if __name__ == "__main__":
    unittest.main()
