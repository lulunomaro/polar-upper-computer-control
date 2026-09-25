"""The evaluator's hit test has to follow a spinning ring, not freeze it at launch (goal §15/§22).

Measured 2026-09-25: ``sim2sim_eval`` called ``simulate_shot`` with the plate snapshot from the top of the
control step, so the impact was tested against the *launch-time* rectangle.  On a 20 rad/s ring the plate
travels about 4 rad (0.27-1.3 m) during the ~0.19 s flight, so that test scored a shot aimed at where the
plate no longer is as a hit, while the training twin sweeps the moving plate on every integration step.
``plates_fn`` restores the moving-plate test; these cases pin both behaviours.
"""

from __future__ import annotations

from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from ballistic.solver import BallisticSolver          # noqa: E402
from evaluation.projectile import simulate_shot       # noqa: E402
from gimbal_lab.assets.gimbal_asset import ChainTargetRing  # noqa: E402

MUZZLE = np.array([0.0, 0.0, 0.35])
SPEED = 25.0
SPIN = 20.0


def _ring() -> ChainTargetRing:
    return ChainTargetRing(distance_m=5.0, spin_rad_s=SPIN)


def _nearest(plates: np.ndarray) -> np.ndarray:
    return plates[int(np.argmin(np.linalg.norm(plates - MUZZLE, axis=1)))]


def _solution(point: np.ndarray):
    solver = BallisticSolver(muzzle_offset_m=0.0)
    solution = solver.solve(point, SPEED, muzzle_position=MUZZLE)
    assert solution.valid
    return solution


def test_the_frozen_snapshot_scores_a_shot_at_the_launch_position_as_a_hit():
    """The old behaviour, kept as the control: aim at the plate where it was, and it counts."""

    ring = _ring()
    plates, normals = ring.state(0.0)
    solution = _solution(_nearest(plates))
    assert simulate_shot(MUZZLE, solution.yaw, solution.pitch, SPEED, plates, normals).hit


def test_the_moving_plate_refuses_that_same_shot():
    """With the plate where it actually is at impact, the same shot misses -- by more than a plate width."""

    ring = _ring()
    plates, normals = ring.state(0.0)
    solution = _solution(_nearest(plates))
    result = simulate_shot(MUZZLE, solution.yaw, solution.pitch, SPEED, plates, normals,
                           plates_fn=lambda since: ring.state(since))
    assert not result.hit


def test_a_shot_led_to_the_impact_point_still_hits():
    """The moving test is not simply stricter: the correct lead is scored as a hit."""

    ring = _ring()
    plates, normals = ring.state(0.0)
    flight = float(np.linalg.norm(_nearest(plates) - MUZZLE)) / SPEED
    future = _nearest(ring.state(flight)[0])
    solution = _solution(future)
    result = simulate_shot(MUZZLE, solution.yaw, solution.pitch, SPEED, plates, normals,
                           plates_fn=lambda since: ring.state(since))
    assert result.hit
