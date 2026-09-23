"""Unified sensor interfaces (project goal §2).

These are the *only* structures the rest of the stack exchanges: the detector, the virtual PnP
sensor in Isaac Lab, the MuJoCo environment and the NUC deployment all produce/consume exactly
these.  They contain nothing that only a simulator can provide -- the whole point is that the same
builder, fed from YOLO+PnP on the robot or from the virtual sensor in simulation, produces the
same observation vector.

All times are **monotonic seconds**.  Never assume "the newest message is the current target
state": the age travels with the data (``measurement_age``, goal §34).
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


def _finite(*values: float) -> bool:
    return all(math.isfinite(float(v)) for v in values)


@dataclass(frozen=True)
class PnPObservation:
    """One armour plate as YOLO + PnP reports it (world frame, metres).

    ``armor_yaw`` is the plate normal's yaw in the world frame -- it is what lets the policy (and
    the ballistic solver) know which way the plate faces, without any simulator-only quantity.
    """

    timestamp: float
    target_valid: bool
    target_id: int
    armor_id: int
    x: float
    y: float
    z: float
    armor_yaw: float
    confidence: float
    # optional extensions (§2) -- may be NaN when the detector does not provide them
    reprojection_error: float = float("nan")
    bbox_size_px: float = float("nan")
    keypoint_confidence: float = float("nan")

    def age(self, now: float) -> float:
        """Seconds since capture; negative (future) is clamped to 0."""

        return max(0.0, float(now) - float(self.timestamp))

    def position(self) -> np.ndarray:
        return np.array([self.x, self.y, self.z], dtype=np.float64)

    def is_usable(self, now: float, max_age: float) -> bool:
        return (bool(self.target_valid) and _finite(self.timestamp, self.x, self.y, self.z,
                                                    self.armor_yaw)
                and self.age(now) <= float(max_age))


@dataclass(frozen=True)
class GimbalObservation:
    """Gimbal feedback + IMU rates, all in the same sign convention as the observation spec."""

    timestamp: float
    yaw: float
    pitch: float
    yaw_velocity: float
    pitch_velocity: float
    imu_yaw_rate: float
    imu_pitch_rate: float

    def is_finite(self) -> bool:
        return _finite(self.timestamp, self.yaw, self.pitch, self.yaw_velocity, self.pitch_velocity,
                       self.imu_yaw_rate, self.imu_pitch_rate)


@dataclass(frozen=True)
class ShooterObservation:
    """Shooter state.  ``heat_state`` is carried but unused in V1 (goal §2)."""

    bullet_speed: float
    estimated_fire_delay: float
    heat_state: float = 0.0
    can_fire: bool = True

    def is_usable(self) -> bool:
        return (self.can_fire and math.isfinite(self.bullet_speed)
                and self.bullet_speed > 0.0 and math.isfinite(self.estimated_fire_delay))


@dataclass(frozen=True)
class HitPointAction:
    """RL action: a *correction* to the predicted future hit point plus a fire logit (goal §4).

    Never a motor command: the ballistic solver turns ``predicted + correction`` into yaw/pitch
    references and the PID (which lives on the STM32 in deployment) tracks them.
    """

    dx: float
    dy: float
    dz: float
    fire_logit: float

    @classmethod
    def from_vector(cls, vector) -> "HitPointAction":
        arr = np.asarray(vector, dtype=np.float64).reshape(-1)
        if arr.size != 4 or not np.isfinite(arr).all():
            raise ValueError(f"action must be 4 finite numbers, got {vector!r}")
        return cls(float(arr[0]), float(arr[1]), float(arr[2]), float(arr[3]))

    def to_vector(self) -> np.ndarray:
        return np.array([self.dx, self.dy, self.dz, self.fire_logit], dtype=np.float64)

    def clamped(self, max_correction_m: float) -> "HitPointAction":
        limit = float(max_correction_m)
        clip = lambda v: float(np.clip(v, -limit, limit))  # noqa: E731
        return HitPointAction(clip(self.dx), clip(self.dy), clip(self.dz), self.fire_logit)

    def hit_point(self, predicted: np.ndarray) -> np.ndarray:
        return np.asarray(predicted, dtype=np.float64).reshape(3) + np.array(
            [self.dx, self.dy, self.dz], dtype=np.float64)

    @property
    def fire(self) -> bool:
        return self.fire_logit > 0.0
