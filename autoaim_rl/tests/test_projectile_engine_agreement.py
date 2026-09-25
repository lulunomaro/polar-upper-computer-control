"""Goal section 15 keeps the two projectile integrators independent; this measures what that costs.

The twin flies the bullet with semi-implicit Euler at the control step and the evaluator with RK4 at
20 us.  Measured 2026-09-25 (scripts/probe_projectile_engines.py), sweeping the vertical aim through the
plate at the delivered arm's bucket-mix distances: the two hit envelopes are identical at 0.655, 1.755 and
4.703 m, and differ by 0.025 deg of aim at 9.612 m -- about 4 mm, against a plate half-height of 71 mm.
So the deliberate independence is not what makes the twin's Static row read lower than the harness's.
"""

from __future__ import annotations

from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from ballistic.solver import BallisticSolver                     # noqa: E402
from evaluation.projectile import simulate_shot                  # noqa: E402
from gimbal_lab.assets.gimbal_asset import ChainTargetRing       # noqa: E402
from probe_projectile_engines import MUZZLE, PLATE_ON, SPEED, euler_hit  # noqa: E402


def test_the_frozen_and_moving_engines_classify_the_same_sweep_identically():
    distance = 4.703
    ring = ChainTargetRing(distance_m=distance, spin_rad_s=0.0)
    plates, _ = ring.state(0.0)
    plate = plates[int(np.argmin(np.linalg.norm(plates - MUZZLE, axis=1)))]
    solution = BallisticSolver(muzzle_offset_m=0.0).solve(plate, SPEED, muzzle_position=MUZZLE)
    assert solution.valid

    for offset_deg in np.arange(-0.6, 0.6001, 0.1):
        pitch = float(solution.pitch) + float(np.radians(offset_deg))
        rk4 = simulate_shot(MUZZLE, float(solution.yaw), pitch, SPEED,
                            np.array([plate]), np.array([PLATE_ON])).hit
        euler = euler_hit(plate, pitch, 0.01)
        assert rk4 == euler, (offset_deg, rk4, euler)
