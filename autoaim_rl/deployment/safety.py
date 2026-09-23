"""Safety wrapper around the policy (project goal §24).

Everything the policy emits passes through here before it can become a gimbal reference or a fire
command, and the wrapper is deliberately dumb and total:

* NaN / Inf action -> zero action, ``fallback`` raised (hold position, fire disabled);
* hit-point correction clamped to ``max_hit_correction_m``;
* yaw / pitch reference rate- and acceleration-limited;
* pitch kept inside the mechanical travel;
* the trigger additionally requires tracking, a fresh measurement, an aim error inside tolerance
  and the cooldown -- i.e. the policy can only fire inside a window the robot accepts.

It is a pure function of its inputs plus a little state (last reference, cooldown), so it is cheap
to test and impossible to bypass by accident.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math

import numpy as np


@dataclass(frozen=True)
class FirePermission:
    require_tracking: bool = True
    require_fresh: bool = True
    max_aim_error_deg: float = 3.0
    cooldown_s: float = 0.1


@dataclass(frozen=True)
class SafetyLimits:
    max_hit_correction_m: float = 0.5
    yaw_limits_rad: tuple[float, float] = (-math.pi, math.pi)
    pitch_limits_rad: tuple[float, float] = (-0.3491, 0.6109)
    max_ref_velocity_rad_s: tuple[float, float] = (3.0, 2.5)
    max_ref_accel_rad_s2: tuple[float, float] = (200.0, 150.0)
    fire: FirePermission = field(default_factory=FirePermission)


@dataclass
class SafetyState:
    yaw_ref: float = 0.0
    pitch_ref: float = 0.0
    yaw_rate: float = 0.0
    pitch_rate: float = 0.0
    fire_timer: float = 0.0


class SafetyWrapper:
    def __init__(self, limits: SafetyLimits | None = None) -> None:
        self.limits = limits or SafetyLimits()
        self.state = SafetyState()

    def reset(self, yaw_ref: float = 0.0, pitch_ref: float = 0.0) -> None:
        self.state = SafetyState(yaw_ref=float(yaw_ref), pitch_ref=float(pitch_ref))

    # -- action ----------------------------------------------------------------------------
    def filter_action(self, action) -> tuple[np.ndarray, dict]:
        """Clamp the hit-point correction; reject non-finite actions outright."""

        arr = np.asarray(action, dtype=np.float64).reshape(-1)
        info = {"fallback": False, "clamped": False}
        if arr.size != 4 or not np.isfinite(arr).all():
            info["fallback"] = True
            return np.zeros(4), info
        limit = self.limits.max_hit_correction_m
        clipped = np.clip(arr[:3], -limit, limit)
        info["clamped"] = bool(np.any(np.abs(arr[:3]) > limit))
        return np.array([clipped[0], clipped[1], clipped[2], arr[3]]), info

    # -- reference -------------------------------------------------------------------------
    def filter_reference(self, yaw_ref: float, pitch_ref: float, dt: float) -> tuple[float, float]:
        """Rate- and acceleration-limit the reference the PID will chase."""

        if not (math.isfinite(yaw_ref) and math.isfinite(pitch_ref) and dt > 0.0):
            return self.state.yaw_ref, self.state.pitch_ref        # hold the last good reference
        lo_p, hi_p = self.limits.pitch_limits_rad
        pitch_ref = float(np.clip(pitch_ref, lo_p, hi_p))
        max_vy, max_vp = self.limits.max_ref_velocity_rad_s
        max_ay, max_ap = self.limits.max_ref_accel_rad_s2
        new_vy = float(np.clip((yaw_ref - self.state.yaw_ref) / dt, -max_vy, max_vy))
        new_vp = float(np.clip((pitch_ref - self.state.pitch_ref) / dt, -max_vp, max_vp))
        self.state.yaw_rate += float(np.clip(new_vy - self.state.yaw_rate, -max_ay * dt,
                                             max_ay * dt))
        self.state.pitch_rate += float(np.clip(new_vp - self.state.pitch_rate, -max_ap * dt,
                                               max_ap * dt))
        lo_y, hi_y = self.limits.yaw_limits_rad
        self.state.yaw_ref = float(np.clip(self.state.yaw_ref + self.state.yaw_rate * dt,
                                           lo_y, hi_y))
        self.state.pitch_ref = float(np.clip(self.state.pitch_ref + self.state.pitch_rate * dt,
                                             lo_p, hi_p))
        return self.state.yaw_ref, self.state.pitch_ref

    # -- fire ------------------------------------------------------------------------------
    def filter_fire(self, requested: bool, dt: float, tracking: bool, fresh: bool,
                    aim_error_deg: float) -> bool:
        self.state.fire_timer = max(0.0, self.state.fire_timer - float(dt))
        perm = self.limits.fire
        allowed = not (
            (perm.require_tracking and not tracking)
            or (perm.require_fresh and not fresh)
            or (not math.isfinite(aim_error_deg))
            or (aim_error_deg > perm.max_aim_error_deg)
            or (self.state.fire_timer > 0.0)
        )
        fire = bool(requested) and allowed
        if fire:
            self.state.fire_timer = perm.cooldown_s
        return fire
