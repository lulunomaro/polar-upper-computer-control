"""The one place coordinate conversions may live (project goal §33).

Rules taken from the goal: no file may do its own ``yaw sign flip``, ``x/y swap`` or ``+pi/2``.
Everything goes through here and every function has a test.

Conventions used across the project:

* ``world``: x forward, y left, z up (right-handed).
* ``yaw``: rotation about +z, **positive to the left**; ``pitch``: about the y axis, **positive
  up**.  ``yaw_pitch_to_direction`` is the single definition of a bore direction.
* ``camera`` frame (what the detector/PnP maths uses): x right, y down, z forward.
* Quaternion order is spelled out in every function name -- the 2026-09-10 incident in this
  workspace was a (x,y,z,w) vs (w,x,y,z) mix-up, so it is never implicit.
"""

from __future__ import annotations

import math

import numpy as np

# Camera (x right, y down, z forward) -> bore (x forward, y left, z up).
# Rows are the bore axes expressed in the camera frame; transpose to go the other way.
CAMERA_TO_BORE = np.array([[0.0, 0.0, 1.0],
                           [-1.0, 0.0, 0.0],
                           [0.0, -1.0, 0.0]], dtype=np.float64)


def camera_to_bore() -> np.ndarray:
    return CAMERA_TO_BORE.copy()


def bore_to_camera() -> np.ndarray:
    return CAMERA_TO_BORE.T.copy()


def yaw_pitch_to_direction(yaw: float, pitch: float) -> np.ndarray:
    cp = math.cos(pitch)
    return np.array([cp * math.cos(yaw), cp * math.sin(yaw), math.sin(pitch)], dtype=np.float64)


def direction_to_yaw_pitch(direction) -> tuple[float, float]:
    d = np.asarray(direction, dtype=np.float64).reshape(3)
    norm = float(np.linalg.norm(d))
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError("direction must be a finite, non-zero 3-vector")
    d = d / norm
    return math.atan2(d[1], d[0]), math.asin(float(np.clip(d[2], -1.0, 1.0)))


def world_to_yaw(yaw: float) -> np.ndarray:
    """Rotation from the world frame into the yaw frame (goal §3 observation frame)."""

    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def euler_zyx_to_matrix(yaw: float, pitch: float, roll: float = 0.0) -> np.ndarray:
    """Intrinsic z-y-x (yaw -> pitch -> roll), the gimbal + chassis chain used here."""

    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    return rz @ ry @ rx


def matrix_to_euler_zyx(matrix) -> tuple[float, float, float]:
    """Inverse of :func:`euler_zyx_to_matrix` (returns yaw, pitch, roll)."""

    m = np.asarray(matrix, dtype=np.float64).reshape(3, 3)
    if not np.allclose(m @ m.T, np.eye(3), atol=1e-9):
        raise ValueError("matrix must be orthonormal")
    pitch = math.asin(float(np.clip(-m[2, 0], -1.0, 1.0)))
    if abs(math.cos(pitch)) < 1e-9:                     # gimbal lock
        yaw = math.atan2(-m[0, 1], m[1, 1])
        roll = 0.0
    else:
        yaw = math.atan2(m[1, 0], m[0, 0])
        roll = math.atan2(m[2, 1], m[2, 2])
    return yaw, pitch, roll


def quat_wxyz_to_matrix(q) -> np.ndarray:
    w, x, y, z = (float(v) for v in np.asarray(q, dtype=np.float64).reshape(4))
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-12:
        raise ValueError("quaternion must be non-zero")
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def quat_xyzw_to_matrix(q) -> np.ndarray:
    """ROS / Isaac Lab (>=3.0) message order (x, y, z, w).  Isaac Lab 2.x used (w, x, y, z)."""

    x, y, z, w = (float(v) for v in np.asarray(q, dtype=np.float64).reshape(4))
    return quat_wxyz_to_matrix((w, x, y, z))
