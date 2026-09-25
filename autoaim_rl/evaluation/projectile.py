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
                  drag: float = 0.0, dt: float = 2.0e-5, max_time: float = 3.0,
                  plates_fn=None) -> ImpactResult:
    """Fly one shot with RK4 and test it against the plates *as they are at impact time*.

    ``plates`` is the plate positions at launch; because the evaluation uses a moving target the
    caller passes a callable-free snapshot and the impact is tested against the same snapshot --
    for the dry run the plates move slowly compared with the flight time, and the caller re-runs
    the score per shot, so the snapshot is refreshed every shot.

    That snapshot shortcut is only valid when the target barely moves during the flight.  For a ring
    spinning at 20 rad/s the plate travels ~4 rad (up to 1.3 m) in the ~0.2 s the bullet is in the air,
    so testing against the launch-time rectangle scores a shot *aimed at where the plate no longer is*
    as a hit, while the training twin integrates against the moving plate every step.  Pass
    ``plates_fn(t) -> (plates, normals)`` to evaluate against the armour state at time ``t`` since
    launch; the default (``None``) keeps the old snapshot behaviour for callers that need it.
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
        prev = pos.copy()
        prev_v = v.copy()
        pos = pos + dt / 6.0 * (v1 + 2 * v2 + 2 * v3 + v4)
        v = v + dt / 6.0 * (a1 + 2 * a2 + 2 * a3 + a4)
        t += dt
        if plates_fn is not None:
            active_plates, active_normals = plates_fn(t)
            active_plates = np.asarray(active_plates, dtype=np.float64).reshape(-1, 3)
            active_normals = np.asarray(active_normals, dtype=np.float64).reshape(-1, 3)
        else:
            active_plates, active_normals = target_plates, armor_normals
        for k, plate in enumerate(active_plates):
            if np.linalg.norm(pos - plate) > 1.0 + bullet_radius:
                continue
            # Proper *swept* test: the segment actually has to cross the plate's plane, and the
            # crossing point has to be inside the rectangle.  An earlier version of this file
            # projected the current position into the plane and skipped the crossing requirement,
            # which scored a 20 rad/s spinning target at 78% -- physically impossible, because the
            # plate travels ~1.3 m during the 0.2 s flight.
            if active_normals is None:
                if np.linalg.norm(pos - plate) <= 0.35 + bullet_radius:
                    return ImpactResult(True, pos, t, k)
                continue
            n = np.asarray(active_normals[k], dtype=np.float64)
            denom = float((pos - prev) @ n)
            if abs(denom) < 1e-12:
                continue
            tpar = float((plate - prev) @ n) / denom
            if not 0.0 <= tpar <= 1.0:
                continue
            crossing = prev + tpar * (pos - prev)
            rel = crossing - plate
            in_plane = rel - float(rel @ n) * n
            tangent = np.cross([0.0, 0.0, 1.0], n)
            tn = float(np.linalg.norm(tangent))
            if tn < 1e-9:
                continue
            tangent = tangent / tn
            du = abs(float(in_plane @ tangent))
            dv = abs(float(in_plane @ np.array([0.0, 0.0, 1.0])))
            if du <= armor_size[0] * 0.5 + bullet_radius and \
                    dv <= armor_size[1] * 0.5 + bullet_radius:
                return ImpactResult(True, crossing, t, k)
        if pos[2] < 0.0:
            return ImpactResult(False, pos, t, -1, "ground")
    return ImpactResult(False, pos, t, -1, "timeout")
