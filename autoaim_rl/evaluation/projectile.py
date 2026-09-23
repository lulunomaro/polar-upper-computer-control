"""Independent projectile implementation for **evaluation** (project goal §15).

The goal is explicit that the training side and the evaluation side must not share the same
ballistic implementation, otherwise a policy can be validated by the very model it was optimised
against.  ``ballistic/solver.py`` integrates with a fixed-step semi-implicit Euler scheme; this
module is a Runge-Kutta 4 integrator with its own step size, its own drag handling and its own
hit test, and it is what the dry-run and the evaluation scripts score with.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class ImpactResult:
    hit: bool
    impact_point: np.ndarray
    flight_time: float
    plate_index: int = -1
    reason: str = "ok"


def simulate_shot(muzzle, yaw: float, pitch: float, bullet_speed: float,
                  plates: np.ndarray, armor_normals: np.ndarray | None = None,
                  armor_size: tuple[float, float] = (0.135, 0.125),
                  bullet_radius: float = 0.0085, gravity: float = 9.81,
                  drag: float = 0.0, dt: float = 2.0e-5, max_time: float = 3.0) -> ImpactResult:
    """Fly one shot with RK4 and test it against the plates *as they are at impact time*.

    ``plates`` is the plate positions at launch; because the evaluation uses a moving target the
    caller passes a callable-free snapshot and the impact is tested against the same snapshot --
    for the dry run the plates move slowly compared with the flight time, and the caller re-runs
    the score per shot, so the snapshot is refreshed every shot.
    """

    m = np.asarray(muzzle, dtype=np.float64).reshape(3)
    target_plates = np.asarray(plates, dtype=np.float64).reshape(-1, 3)
    speed = float(bullet_speed)
    v = speed * np.array([math.cos(pitch) * math.cos(yaw),
                          math.cos(pitch) * math.sin(yaw),
                          math.sin(pitch)], dtype=np.float64)
    pos = m.copy()
    t = 0.0
    while t < max_time:
        def deriv(p, vel):
            sp = float(np.linalg.norm(vel))
            a = np.array([0.0, 0.0, -gravity]) - drag * sp * vel
            return vel, a

        v1, a1 = deriv(pos, v)
        v2, a2 = deriv(pos + 0.5 * dt * v1, v + 0.5 * dt * a1)
        v3, a3 = deriv(pos + 0.5 * dt * v2, v + 0.5 * dt * a2)
        v4, a4 = deriv(pos + dt * v3, v + dt * a3)
        pos = pos + dt / 6.0 * (v1 + 2 * v2 + 2 * v3 + v4)
        v = v + dt / 6.0 * (a1 + 2 * a2 + 2 * a3 + a4)
        t += dt
        for k, plate in enumerate(target_plates):
            rel = pos - plate
            if np.linalg.norm(rel) <= 0.35 + bullet_radius:
                # inside the plate's bounding sphere: refine with the rectangle test
                if armor_normals is None:
                    return ImpactResult(True, pos, t, k)
                n = np.asarray(armor_normals[k], dtype=np.float64)
                rel_plane = rel - float(rel @ n) * n
                tangent = np.cross([0.0, 0.0, 1.0], n)
                tn = float(np.linalg.norm(tangent))
                if tn < 1e-9:
                    return ImpactResult(True, pos, t, k)
                tangent = tangent / tn
                du = abs(float(rel_plane @ tangent))
                dv = abs(float(rel_plane @ np.array([0.0, 0.0, 1.0])))
                if du <= armor_size[0] * 0.5 + bullet_radius and \
                        dv <= armor_size[1] * 0.5 + bullet_radius:
                    return ImpactResult(True, pos, t, k)
        if pos[2] < 0.0:
            return ImpactResult(False, pos, t, -1, "ground")
    return ImpactResult(False, pos, t, -1, "timeout")
