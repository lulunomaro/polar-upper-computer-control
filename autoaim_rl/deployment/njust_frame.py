"""NJust's geometry frame -> the plate sample the twin's actor was trained on.

Why this module exists: on the NUC the RL chain carried *its own* YOLO, so the control loop fell to
19-20 Hz and the detector ran right on its confidence threshold (`docs/AUTOAIM_RL_NUC_TRIAL_20260923.md`).
The agreed integration is the other way round -- the container's C++ tracker publishes the ring geometry
at 100 Hz and the RL side only turns it into the observation.  `docs/AUTOAIM_NJUST_INTERFACE.md` pins the
26-number layout this parses.

Two things have to match the twin *exactly*, or the policy sees a different task:

* **which plate counts as measured** -- the same face-on/range rule as the camera model, so the constants
  come from :mod:`common.measurement_model` instead of being re-typed here;
* **the plate's ``armor_yaw``** -- built from the EKF centre the frame carries (``point - centre``), the
  same construction the twin's ``ring_track`` base uses.

Nothing here talks to ROS.  The subscriber is a thin wrapper around :func:`parse_frame` and
:func:`selected_sample` so this logic stays testable off the robot.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

import numpy as np

from common.measurement_model import FACING_COS_THRESHOLD, MAX_PLATE_RANGE_M

# The layout AUTOAIM_NJUST_INTERFACE.md pins; keep the two in step (a test reads the document).
STATE_FIELDS = ("x", "y", "z", "vx", "vy", "vz", "rotation_angle", "rotation_speed",
                "radius_forward", "radius_lateral", "height_lateral")
N_STATE = len(STATE_FIELDS)
AIM_POINTS = 4
FRAME_DIM = N_STATE + 3 * AIM_POINTS + 3          # 11 + 12 + control + shoot + capture time


@dataclass(frozen=True)
class NjustFrame:
    """One tracker frame: EKF state, the four modelled aim points, and the trigger flags."""

    state: np.ndarray            # (11,)  metres, rad, rad/s
    points: np.ndarray           # (4, 3) world frame, metres
    control: bool
    shoot: bool
    capture_t: float             # seconds, same clock as the gimbal state

    @property
    def centre(self) -> np.ndarray:
        """The ring centre the tracker is modelling (``state[:3]``)."""

        return self.state[:3]


def parse_frame(values: Sequence[float]) -> NjustFrame:
    """Validate and unpack one 26-number ``Float64MultiArray``."""

    array = np.asarray(values, dtype=float).reshape(-1)
    if array.size != FRAME_DIM:
        raise ValueError(f"geometry frame must be {FRAME_DIM} numbers, got {array.size}")
    if not np.isfinite(array).all():
        raise ValueError("geometry frame contains a non-finite number")
    points = array[N_STATE:N_STATE + 3 * AIM_POINTS].reshape(AIM_POINTS, 3)
    return NjustFrame(state=array[:N_STATE].copy(), points=points.copy(),
                      control=bool(array[N_STATE + 3 * AIM_POINTS] > 0.5),
                      shoot=bool(array[N_STATE + 3 * AIM_POINTS + 1] > 0.5),
                      capture_t=float(array[N_STATE + 3 * AIM_POINTS + 2]))


def armor_yaw(point: np.ndarray, centre: np.ndarray) -> float:
    """The plate normal's yaw, as the camera model reports it (``point - centre``, z ignored)."""

    return float(math.atan2(float(point[1] - centre[1]), float(point[0] - centre[0])))


def closest_plate(frame: NjustFrame, muzzle: np.ndarray | None = None) -> int | None:
    """Index of the plate the camera model would have measured, or ``None`` if none qualifies.

    Same rule as ``ChainVecEnv._sample_measurement``: among the plates facing the muzzle by at least
    ``FACING_COS_THRESHOLD``, take the nearest one, and only if it is inside ``MAX_PLATE_RANGE_M``.
    """

    origin = np.zeros(3) if muzzle is None else np.asarray(muzzle, dtype=float)
    centre = frame.centre
    rel = frame.points - origin
    rng = np.linalg.norm(rel, axis=-1)
    normals = (frame.points - centre) / np.maximum(np.linalg.norm(frame.points - centre, axis=-1, keepdims=True), 1e-6)
    facing = (normals * (-rel / np.maximum(rng, 1e-3)[:, None])).sum(-1)
    qualified = facing > FACING_COS_THRESHOLD
    if not qualified.any():
        return None
    score = np.where(qualified, 1.0 / np.maximum(rng, 1e-3), -np.inf)
    best = int(np.argmax(score))
    if rng[best] > MAX_PLATE_RANGE_M:
        return None
    return best


def selected_sample(frame: NjustFrame, muzzle: np.ndarray | None = None,
                    confidence: float = 1.0):
    """The frame as one ``PlateSample`` for ``deployment.pnp_bridge.PnpActorBridge``.

    Returns ``None`` when the tracker is not locked, when no plate qualifies, or when the plate is out of
    range -- the caller then feeds the bridge ``sample=None`` and the bridge holds, which is exactly the
    behaviour the twin's held-measurement path produces.
    """

    from deployment.pnp_bridge import PlateSample

    if not frame.control:
        return None
    index = closest_plate(frame, muzzle)
    if index is None:
        return None
    point = frame.points[index]
    return PlateSample(position=np.asarray(point, dtype=float),
                       armor_yaw=armor_yaw(point, frame.centre),
                       confidence=float(confidence), capture_t=float(frame.capture_t),
                       armor_id=int(index))
