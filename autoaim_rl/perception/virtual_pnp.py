"""Virtual PnP sensor (project goal §10 + §11).

Training must **not** render RGB and run YOLO in every Isaac environment.  Instead the simulator's
ground truth goes through: camera projection -> PnP-like measurement model -> noise/bias/latency/
dropout/outlier -> the same ``PnPObservation`` the robot's YOLO+PnP produces.  The policy cannot
tell the two apart, which is the whole point.

Two requirements are easy to get wrong and are explicit in the goal:

* **depth noise must grow with distance** (``sigma_depth = f(distance)``), not a fixed Gaussian;
* **latency is a queue**, not a random number added to the observation: what arrives now was
  measured ``latency`` seconds ago, and the timestamps say so.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Sequence

import numpy as np

from common.interfaces import PnPObservation
from common.measurement_model import FACING_COS_THRESHOLD, MAX_PLATE_RANGE_M
from common.transforms import CAMERA_TO_BORE, world_to_yaw


@dataclass(frozen=True)
class CameraIntrinsics:
    width_px: int = 1280
    height_px: int = 720
    fov_h_deg: float = 55.0
    mount_rotation: np.ndarray = field(
        default_factory=lambda: CAMERA_TO_BORE.copy())
    frame_margin_px: float = 0.0

    def __post_init__(self) -> None:
        if self.width_px <= 0 or self.height_px <= 0:
            raise ValueError("resolution must be positive")
        if not 1.0 <= self.fov_h_deg <= 179.0:
            raise ValueError("fov_h_deg out of range")

    @property
    def f_px(self) -> float:
        return (self.width_px * 0.5) / math.tan(math.radians(self.fov_h_deg) * 0.5)

    @property
    def principal_point(self) -> np.ndarray:
        return np.array([self.width_px * 0.5, self.height_px * 0.5], dtype=np.float64)

    def project(self, bore_point: np.ndarray) -> tuple[float, float] | None:
        """Project a point given in the **bore** frame; ``None`` when it is behind the camera.

        ``mount_rotation`` maps camera-frame vectors into the bore frame (see
        ``common/transforms``), so going the other way is its transpose -- using it directly put
        every plate "behind" the camera in the first version of this file.
        """

        cam = self.mount_rotation.T @ np.asarray(bore_point, dtype=np.float64).reshape(3)
        if cam[2] <= 0.05:
            return None
        f = self.f_px
        cx, cy = self.principal_point
        return f * cam[0] / cam[2] + cx, f * cam[1] / cam[2] + cy

    def in_frame(self, uv: tuple[float, float] | None) -> bool:
        if uv is None:
            return False
        u, v = uv
        m = self.frame_margin_px
        return (m <= u <= self.width_px - m) and (m <= v <= self.height_px - m)


@dataclass(frozen=True)
class VirtualPnPConfig:
    # ranges are the engineering ranges from the goal (§13) unless noted
    depth_sigma_frac: tuple[float, float] = (0.05, 0.08)      # PnP depth error, distance-scaled
    lateral_sigma_px: tuple[float, float] = (0.4, 1.5)
    yaw_sigma_deg: tuple[float, float] = (2.0, 5.0)           # armor_yaw noise
    depth_bias_frac: tuple[float, float] = (-0.02, 0.02)
    xyz_bias_m: tuple[float, float] = (-0.01, 0.01)
    yaw_bias_deg: tuple[float, float] = (-2.0, 2.0)
    latency_s: tuple[float, float] = (0.005, 0.070)           # vision delay 5-70 ms
    jitter_s: float = 0.002
    dropout_p: float = 0.0                                    # 0-10 %
    burst_dropout_frames: tuple[int, int] = (1, 5)
    outlier_p: float = 0.0
    outlier_angle_deg: float = 20.0
    max_range_m: float = 12.0
    min_confidence: float = 0.05

    def validate(self) -> None:
        for name in ("depth_sigma_frac", "lateral_sigma_px", "yaw_sigma_deg", "depth_bias_frac",
                     "xyz_bias_m", "yaw_bias_deg", "latency_s"):
            lo, hi = getattr(self, name)
            if not (math.isfinite(lo) and math.isfinite(hi)) or lo > hi:
                raise ValueError(f"{name} must be an ordered finite pair")
        if not 0.0 <= self.dropout_p <= 1.0 or not 0.0 <= self.outlier_p <= 1.0:
            raise ValueError("dropout_p/outlier_p must be probabilities")
        lo, hi = self.burst_dropout_frames
        if lo < 1 or hi < lo:
            raise ValueError("burst_dropout_frames must be >= 1 and ordered")


class VirtualPnPSensor:
    """Ground truth in, ``PnPObservation`` list out -- with a real latency queue in between."""

    def __init__(self, camera: CameraIntrinsics | None = None,
                 config: VirtualPnPConfig | None = None, seed: int = 0,
                 armor_count: int = 4) -> None:
        self.camera = camera or CameraIntrinsics()
        self.cfg = config or VirtualPnPConfig()
        self.cfg.validate()
        self.armor_count = int(armor_count)
        self.rng = np.random.default_rng(int(seed))
        # Per-run calibration constants: a real chain has one mounting/calibration, so these are
        # drawn once and then stay fixed across frames.
        u = self.rng.uniform
        self.depth_bias_frac = float(u(*self.cfg.depth_bias_frac))
        self.xyz_bias_m = self.rng.uniform(*self.cfg.xyz_bias_m, size=3)
        self.yaw_bias_rad = math.radians(float(u(*self.cfg.yaw_bias_deg)))
        self.depth_sigma_frac = float(u(*self.cfg.depth_sigma_frac))
        self.lateral_sigma_px = float(u(*self.cfg.lateral_sigma_px))
        self.yaw_sigma_rad = math.radians(float(u(*self.cfg.yaw_sigma_deg)))
        self.latency_s = float(u(*self.cfg.latency_s))
        self.reset()

    def reset(self) -> None:
        self._queue: list[tuple[float, np.ndarray, np.ndarray, np.ndarray]] = []
        self._burst_left = 0
        self.frames_total = 0
        self.frames_dropped = 0
        self.outlier_count = 0

    # -- helpers ---------------------------------------------------------------------------
    @property
    def frames_emitted(self) -> int:
        return self.frames_total - self.frames_dropped

    def _drop_this_frame(self) -> bool:
        if self._burst_left > 0:
            self._burst_left -= 1
            return True
        if self.rng.random() < self.cfg.dropout_p:
            lo, hi = self.cfg.burst_dropout_frames
            self._burst_left = int(self.rng.integers(lo, hi + 1)) - 1
            return True
        return False

    def start_burst(self, frames: int | None = None) -> int:
        """Open a burst dropout of ``frames`` (random 1-5 when omitted).

        Used by the scripted evaluation scenarios ("PnP dropout" in ``configs/evaluation.yaml``)
        and by tests, so an outage can be *placed* instead of hoped for.
        """

        lo, hi = self.cfg.burst_dropout_frames
        n = int(self.rng.integers(lo, hi + 1)) if frames is None else int(frames)
        if n < 1:
            raise ValueError("burst length must be >= 1")
        # the counter is consumed by the frame that is dropped, so start it at ``n``
        self._burst_left = max(self._burst_left, n)
        return n

    def step(self, t: float, plates_world: Sequence[np.ndarray], armor_yaws: Sequence[float],
             gimbal_yaw: float, gimbal_pitch: float,
             muzzle_world: Sequence[float] | None = None) -> list[PnPObservation]:
        """Feed the simulator state at time ``t``; get the frames that have *arrived* by now."""

        if not math.isfinite(t):
            raise ValueError("t must be finite")
        plates = np.asarray(plates_world, dtype=np.float64).reshape(-1, 3)
        yaws = np.asarray(armor_yaws, dtype=np.float64).reshape(-1)
        muzzle = (np.zeros(3) if muzzle_world is None
                  else np.asarray(muzzle_world, dtype=np.float64).reshape(3))
        pose = np.array([gimbal_yaw, gimbal_pitch], dtype=np.float64)
        self._queue.append((float(t), plates.copy(), yaws.copy(), muzzle.copy()))
        # a real pipeline keeps only snapshots that are still useful
        self._queue = [item for item in self._queue if t - item[0] <= 2.0]
        ready = [item for item in self._queue if t - item[0] >= self.latency_s]
        if not ready:
            return []
        t_cap, plates_cap, yaws_cap, muzzle_cap = ready[-1]
        for item in ready:
            self._queue.remove(item)
        self.frames_total += 1
        if self._drop_this_frame():
            self.frames_dropped += 1
            return []
        return self._measure(t_cap, plates_cap, yaws_cap, muzzle_cap, pose)

    def _measure(self, t_cap: float, plates: np.ndarray, yaws: np.ndarray, muzzle: np.ndarray,
                 pose: np.ndarray) -> list[PnPObservation]:
        out: list[PnPObservation] = []
        yaw, _ = float(pose[0]), float(pose[1])
        rot = world_to_yaw(yaw)
        for i in range(plates.shape[0]):
            rel_world = plates[i] - muzzle
            bore = rot @ rel_world
            uv = self.camera.project(bore)
            if not self.camera.in_frame(uv):
                continue                                   # behind the camera or outside the frame
            true_range = float(np.linalg.norm(rel_world))
            # The camera can only see a plate whose normal points back at the muzzle, and only inside
            # the engagement range.  These are the same two numbers the twin selects with and the robot
            # side rebuilds with (``common.measurement_model``); without the facing test the sensor
            # emitted edge-on and back-facing plates, the harness's "highest confidence" then picked
            # one of those about a quarter of the time, and the policy was handed a plate no detector
            # could see.  Measured before the gate: agreement with the camera model 51-62 %, invisible
            # plates 25-39 % of frames (scripts/probe_harness_plate_selection.py).
            normal = np.array([math.cos(float(yaws[i])), math.sin(float(yaws[i])), 0.0])
            facing = float(normal @ (-rel_world / max(true_range, 1e-9)))
            if true_range > MAX_PLATE_RANGE_M or facing <= FACING_COS_THRESHOLD:
                continue
            # depth: multiplicative, distance-scaled error (+ per-run bias)
            depth = true_range * (1.0 + self.depth_bias_frac
                                  + float(self.rng.normal(0.0, self.depth_sigma_frac)))
            # lateral: pixel noise converted to metres at this depth, in the bore frame
            sigma_lat = self.lateral_sigma_px * max(true_range, 1e-3) / self.camera.f_px
            lateral = self.rng.normal(0.0, sigma_lat, size=2)
            bore_meas = bore * (depth / max(true_range, 1e-6))
            bore_meas[1] += float(lateral[0])
            bore_meas[2] += float(lateral[1])
            pos = muzzle + rot.T @ bore_meas + self.xyz_bias_m
            armor_yaw = float(yaws[i]) + self.yaw_bias_rad + float(
                self.rng.normal(0.0, self.yaw_sigma_rad))
            if self.rng.random() < self.cfg.outlier_p:
                self.outlier_count += 1
                ang = math.radians(self.cfg.outlier_angle_deg)
                ca, sa = math.cos(ang), math.sin(ang)
                d = pos - muzzle
                pos = muzzle + np.array([d[0] * ca - d[1] * sa, d[0] * sa + d[1] * ca, d[2]])
            conf = float(np.clip(1.0 - true_range / self.cfg.max_range_m,
                                 self.cfg.min_confidence, 0.99))
            conf = float(np.clip(conf * (1.0 - 0.1 * abs(float(self.rng.normal()))), 0.0, 1.0))
            out.append(PnPObservation(
                timestamp=t_cap + float(self.rng.uniform(-self.cfg.jitter_s, self.cfg.jitter_s)),
                target_valid=True, target_id=1, armor_id=i,
                x=float(pos[0]), y=float(pos[1]), z=float(pos[2]),
                armor_yaw=armor_yaw, confidence=conf,
                reprojection_error=float(abs(self.rng.normal(0.0, 1.0))),
                bbox_size_px=float(2.0 * self.camera.f_px * 0.0675 / max(true_range, 1e-3)),
                keypoint_confidence=conf))
        out.sort(key=lambda obs: obs.confidence, reverse=True)
        return out
