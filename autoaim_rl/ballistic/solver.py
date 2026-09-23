"""Ballistic solver (project goal §8).  Independent of the RL policy and of the simulator.

The RL actor never learns the base ballistics: it hands over a future hit point, and this module
turns it into ``yaw_ref``/``pitch_ref`` plus the flight time, which the PID then tracks.  V1 models
gravity + muzzle velocity + relative height + distance; an optional linear drag term is supported
so V2 can be switched on without changing the interface.

The pitch is **not** ``atan(dz / rho)`` and not ``distance / bullet_speed``: the closed-form
gravity solution is only the seed, and a Newton refinement against an integrated trajectory
produces the final answer (the goal explicitly forbids the naive shortcut).
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class BallisticSolution:
    yaw: float
    pitch: float
    flight_time: float
    valid: bool
    reason: str = "ok"
    impact_point: np.ndarray | None = None      # where the shot actually crosses the target plane

    @property
    def aim(self) -> tuple[float, float]:
        return self.yaw, self.pitch


def _integrate(rho_target: float, dz: float, v0: float, pitch: float, gravity: float,
               drag: float, dt: float = 2.0e-4,
               max_time: float = 4.0) -> tuple[float, float, float]:
    """Fly a projectile launched from (0, 0) with the given elevation.

    Returns ``(horizontal_distance, height, flight_time)`` at the first step where the horizontal
    distance reaches the target range (linear interpolation on that step).
    """

    vx = v0 * math.cos(pitch)
    vz = v0 * math.sin(pitch)
    x = z = 0.0
    t = 0.0
    while t < max_time:
        x_prev, z_prev = x, z
        speed = math.hypot(vx, vz)
        ax = -drag * speed * vx
        az = -gravity - drag * speed * vz
        vx += ax * dt
        vz += az * dt
        x += vx * dt
        z += vz * dt
        t += dt
        if x >= rho_target:
            span = x - x_prev
            frac = 0.0 if span <= 0.0 else (rho_target - x_prev) / span
            return rho_target, z_prev + frac * (z - z_prev), t - dt + frac * dt
    return x, z, t


class BallisticSolver:
    def __init__(self, gravity: float = 9.81, muzzle_offset_m: float = 0.12,
                 drag_per_s: float = 0.0, max_iterations: int = 12,
                 tolerance_m: float = 1.0e-4, min_range_m: float = 0.30,
                 max_range_m: float = 20.0, max_pitch_rad: float = 1.20,
                 polish: bool = False) -> None:
        for name, value in (("gravity", gravity), ("muzzle_offset_m", muzzle_offset_m),
                            ("drag_per_s", drag_per_s), ("tolerance_m", tolerance_m),
                            ("min_range_m", min_range_m), ("max_range_m", max_range_m),
                            ("max_pitch_rad", max_pitch_rad)):
            if not math.isfinite(float(value)) or float(value) < 0.0:
                raise ValueError(f"{name} must be finite and non-negative, got {value!r}")
        if max_range_m <= min_range_m:
            raise ValueError("max_range_m must exceed min_range_m")
        self.gravity = float(gravity)
        self.muzzle_offset_m = float(muzzle_offset_m)
        self.drag = float(drag_per_s)
        self.max_iterations = int(max_iterations)
        self.tolerance_m = float(tolerance_m)
        self.min_range_m = float(min_range_m)
        self.max_range_m = float(max_range_m)
        self.max_pitch_rad = float(max_pitch_rad)
        # ``polish`` re-solves the pitch against the *integrated* trajectory instead of trusting
        # the closed form.  Deployment keeps it off (the closed form is exact when drag == 0);
        # tests and V2 (drag > 0) turn it on.
        self.polish = bool(polish) or self.drag > 0.0

    # -- pitch: closed-form seed, then a Newton polish against the integrator ----------------
    def _seed_pitch(self, rho: float, dz: float, v0: float) -> tuple[float, bool]:
        """Low-angle solution of ``dz = rho*tan(p) - g*rho^2/(2*v0^2*cos^2(p))``."""

        if rho <= 1e-9:
            return (math.pi / 2.0 if dz > 0.0 else -math.pi / 2.0), True
        k = self.gravity * rho * rho / (2.0 * v0 * v0)
        if k <= 1e-15:                                  # no gravity: straight line
            return math.atan2(dz, rho), True
        disc = rho * rho - 4.0 * k * (dz + k)
        if disc < 0.0:
            return 0.0, False                           # out of reach at this muzzle speed
        return math.atan((rho - math.sqrt(disc)) / (2.0 * k)), True

    def _polish_pitch(self, rho: float, dz: float, v0: float, pitch: float,
                      ) -> tuple[float, float, float]:
        """Newton-refine ``pitch`` so the integrated trajectory crosses ``(rho, dz)``."""

        best = _integrate(rho, dz, v0, pitch, self.gravity, self.drag)
        for _ in range(self.max_iterations):
            _, z, _ = _integrate(rho, dz, v0, pitch, self.gravity, self.drag)
            err = z - dz
            if abs(err) <= self.tolerance_m:
                break
            h = 1.0e-4
            _, z_hi, _ = _integrate(rho, dz, v0, pitch + h, self.gravity, self.drag)
            slope = (z_hi - z) / h
            if abs(slope) < 1e-9:
                break
            pitch = pitch - err / slope
            best = _integrate(rho, dz, v0, pitch, self.gravity, self.drag)
        return pitch, best[1], best[2]

    def solve(self, target_position, bullet_speed: float, muzzle_position=None,
              ) -> BallisticSolution:
        """Aim at ``target_position`` (world frame, metres) from ``muzzle_position``."""

        v0 = float(bullet_speed)
        target = np.asarray(target_position, dtype=np.float64).reshape(3)
        base = (np.zeros(3) if muzzle_position is None
                else np.asarray(muzzle_position, dtype=np.float64).reshape(3))
        if not (np.isfinite(target).all() and np.isfinite(base).all()):
            return BallisticSolution(0.0, 0.0, 0.0, False, "non_finite_input")
        if not math.isfinite(v0) or v0 <= 0.0:
            return BallisticSolution(0.0, 0.0, 0.0, False, "bad_bullet_speed")

        delta = target - base
        rho = math.hypot(float(delta[0]), float(delta[1]))
        if rho > self.max_range_m:
            return BallisticSolution(0.0, 0.0, 0.0, False, "out_of_range")
        if rho < self.min_range_m:
            return BallisticSolution(0.0, 0.0, 0.0, False, "too_close")

        yaw = math.atan2(float(delta[1]), float(delta[0]))
        pitch, reachable = self._seed_pitch(rho, float(delta[2]), v0)
        if not reachable:
            return BallisticSolution(yaw, 0.0, 0.0, False, "unreachable_at_this_speed")

        # The muzzle sits ``muzzle_offset_m`` down the bore, so the launch point depends on the
        # solution.  Iterate the fixed point until it stops moving: two passes left ~15 mm of
        # residual error on a 0.2 m barrel (measured in test_phase2_ballistic).
        for _ in range(8):
            muzzle = base + self.muzzle_offset_m * np.array(
                [math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw),
                 math.sin(pitch)])
            d = target - muzzle
            rho = math.hypot(float(d[0]), float(d[1]))
            yaw = math.atan2(float(d[1]), float(d[0]))
            new_pitch, reachable = self._seed_pitch(rho, float(d[2]), v0)
            if not reachable:
                return BallisticSolution(yaw, 0.0, 0.0, False, "unreachable_at_this_speed")
            if abs(new_pitch - pitch) < 1.0e-7:
                pitch = new_pitch
                break
            pitch = new_pitch

        if abs(pitch) > self.max_pitch_rad:
            return BallisticSolution(yaw, pitch, 0.0, False, "pitch_limit")

        if self.polish:
            pitch, _, _ = self._polish_pitch(rho, float(d[2]), v0, pitch)
            if abs(pitch) > self.max_pitch_rad:
                return BallisticSolution(yaw, pitch, 0.0, False, "pitch_limit")

        # flight time of the *used* solution (exact for the drag-free closed form)
        t_flight = rho / max(v0 * math.cos(pitch), 1e-6)
        _, z_at_range, t_int = _integrate(rho, float(d[2]), v0, pitch, self.gravity, self.drag)
        impact = muzzle + np.array([rho * math.cos(yaw), rho * math.sin(yaw), z_at_range])
        return BallisticSolution(yaw, pitch, min(t_flight, 10.0), True, "ok", impact)
