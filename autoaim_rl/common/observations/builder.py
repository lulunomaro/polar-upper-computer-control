"""The single observation implementation (project goal §3).

The same class is used by Isaac Lab training, the MuJoCo sim2sim evaluation and the NUC
deployment.  Training must not grow a second copy of this maths: the actor sees only what the
robot can produce.

Deliberately NOT in the observation (goal §3, §0.4):

* ``target_vx`` / ``target_vy`` / ``target_vz``
* ``target_omega``
* ``true_spin_center`` / ``true_armor_phase``

Those are simulator-only (or PnP-differentiation-only) quantities.  Estimating them from the
observation history is exactly what the recurrent policy is for; the privileged critic may read
them during training (goal §5).

Performance note: this implementation is numpy because deployment is numpy/C++-adjacent and the
numbers must be identical in both places.  Training runs it once per environment per control step
through the vectorised twin (``isaac/autoaim/autoaim_vec.py``); that twin is kept numerically
equivalent to this builder and the equivalence is asserted in
``tests/test_phase1_observation.py``.
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from ..interfaces import GimbalObservation, HitPointAction, PnPObservation, ShooterObservation

# Field order == the actor's input order.  Deployment, training and MuJoCo all read this list.
OBS_FIELDS: tuple[str, ...] = (
    "target_x", "target_y", "target_z",
    "sin_armor_yaw", "cos_armor_yaw",
    "confidence", "target_valid", "measurement_age",
    "gimbal_yaw", "gimbal_pitch", "gimbal_yaw_velocity", "gimbal_pitch_velocity",
    "imu_yaw_rate", "imu_pitch_rate",
    "bullet_speed", "estimated_fire_delay",
    "dt",
)
PREV_ACTION_DIM = 4          # HitPointAction: dx, dy, dz, fire_logit
OBS_DIM = len(OBS_FIELDS) + PREV_ACTION_DIM


@dataclass(frozen=True)
class ObsNormalization:
    """Normalisation constants.  Saved next to the checkpoint and loaded by deployment."""

    pos_scale_m: float = 10.0
    angle_scale_rad: float = math.pi
    rate_scale_rad_s: float = 10.0
    age_scale_s: float = 0.2
    bullet_speed_scale_mps: float = 30.0
    fire_delay_scale_s: float = 0.05
    dt_scale_s: float = 0.01
    clip: float = 5.0

    def __post_init__(self) -> None:
        for key, value in asdict(self).items():
            if not math.isfinite(float(value)) or float(value) <= 0.0:
                raise ValueError(f"{key} must be finite and positive, got {value!r}")

    def to_dict(self) -> dict:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict) -> "ObsNormalization":
        known = {f for f in cls().__dataclass_fields__}
        return cls(**{k: float(v) for k, v in data.items() if k in known})


class ObservationBuilder:
    """Sensor interfaces in, normalised actor observation out."""

    def __init__(self, normalization: ObsNormalization | None = None,
                 max_measurement_age_s: float = 0.25) -> None:
        if not math.isfinite(max_measurement_age_s) or max_measurement_age_s <= 0.0:
            raise ValueError("max_measurement_age_s must be finite and positive")
        self.norm = normalization or ObsNormalization()
        self.max_measurement_age_s = float(max_measurement_age_s)

    # -- introspection used by tests and by the export script -------------------------------
    @property
    def obs_dim(self) -> int:
        return OBS_DIM

    @property
    def field_names(self) -> tuple[str, ...]:
        return OBS_FIELDS + ("prev_dx", "prev_dy", "prev_dz", "prev_fire_logit")

    def metadata(self) -> dict:
        return {"obs_fields": list(OBS_FIELDS), "obs_dim": OBS_DIM,
                "prev_action_dim": PREV_ACTION_DIM,
                "max_measurement_age_s": self.max_measurement_age_s,
                "normalization": self.norm.to_dict()}

    def save(self, path: str | Path) -> None:
        Path(path).write_text(json.dumps(self.metadata(), indent=2) + "\n", encoding="utf8")

    @classmethod
    def load(cls, path: str | Path) -> "ObservationBuilder":
        data = json.loads(Path(path).read_text(encoding="utf8"))
        if list(data.get("obs_fields", [])) != list(OBS_FIELDS):
            raise ValueError("observation layout mismatch: refusing to load a stale builder")
        return cls(ObsNormalization.from_dict(data.get("normalization", {})),
                   float(data.get("max_measurement_age_s", 0.25)))

    # -- the actual maths -------------------------------------------------------------------
    def build(self, pnp: PnPObservation, gimbal: GimbalObservation, shooter: ShooterObservation,
              now: float, dt: float, previous_action,
              age_s: float | None = None) -> np.ndarray:
        """One actor observation, normalised and clipped.

        Raises on non-finite sensor input rather than emitting a NaN action: a NaN here becomes a
        NaN gimbal reference, and the safety layer (goal §24) is the second line of defence, not
        the first.
        """

        if not gimbal.is_finite():
            raise ValueError("gimbal observation is not finite")
        if not math.isfinite(float(now)) or not math.isfinite(float(dt)) or dt <= 0.0:
            raise ValueError("now/dt must be finite and dt > 0")
        prev = (previous_action if isinstance(previous_action, HitPointAction)
                else HitPointAction.from_vector(previous_action))

        usable = pnp.is_usable(now, self.max_measurement_age_s)
        # ``age_s`` lets a caller that tracks its own staleness (e.g. "seconds since the last valid
        # frame", which a timestamp cannot express for an *invalid* sample) supply it explicitly.
        # Without it the age comes from the measurement timestamp, and an unusable sample is
        # reported as maximally stale.
        if age_s is None:
            age = (min(pnp.age(now), self.max_measurement_age_s) if usable
                   else self.max_measurement_age_s)
        else:
            age = float(np.clip(age_s, 0.0, self.max_measurement_age_s))
        valid = 1.0 if usable else 0.0
        n = self.norm
        vec = np.array([
            pnp.x / n.pos_scale_m,
            pnp.y / n.pos_scale_m,
            pnp.z / n.pos_scale_m,
            math.sin(pnp.armor_yaw),             # plate facing, not target velocity
            math.cos(pnp.armor_yaw),
            float(pnp.confidence),
            valid,
            age / n.age_scale_s,
            gimbal.yaw / n.angle_scale_rad,
            gimbal.pitch / n.angle_scale_rad,
            gimbal.yaw_velocity / n.rate_scale_rad_s,
            gimbal.pitch_velocity / n.rate_scale_rad_s,
            gimbal.imu_yaw_rate / n.rate_scale_rad_s,
            gimbal.imu_pitch_rate / n.rate_scale_rad_s,
            shooter.bullet_speed / n.bullet_speed_scale_mps,
            shooter.estimated_fire_delay / n.fire_delay_scale_s,
            float(dt) / n.dt_scale_s,
            *prev.to_vector(),
        ], dtype=np.float64)
        if vec.size != OBS_DIM:
            raise AssertionError(f"observation layout drifted: {vec.size} != {OBS_DIM}")
        if not np.isfinite(vec).all():
            raise ValueError("observation is not finite")
        return np.clip(vec, -n.clip, n.clip)
