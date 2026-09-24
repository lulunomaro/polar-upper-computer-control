r"""YOLO + RL auto-aim inference chain (camera -> detector -> PnP -> tracker -> policy -> command).

This is the deployment half of the auto-aim work: an existing (pretrained, *not* retrained) armour
detector supplies the detections, and the RL policy trained in Isaac Lab turns them into gimbal rate
commands plus a trigger.  The observation layout follows
``isaac/autoaim/autoaim_vec.py`` -- if a number or a frame convention drifts, the policy silently
sees a different task, so the constants below are duplicated *deliberately* and checked by
``isaac/autoaim/tests/test_autoaim_pipeline.py``.

Frame conventions
  * detector/camera: OpenCV pinhole, +z forward, +x right, +y down;
  * policy/bore frame: +x forward, +y left, +z up, origin at the muzzle, aligned with the bore
    (the camera is assumed rigidly bore-aligned; a fixed mount rotation can be supplied).

Tracks are stored in a fixed world frame, with +z up and the muzzle as origin.
The caller supplies capture-time yaw/pitch (positive pitch points UP, as in training).
Raw ONNX inputs differ from the C++ OpenVINO preprocessing wrapper in shenzhen.hpp:
onnxruntime takes NCHW RGB / 255, float16 for 0526 and float32 for 0708.
The output is (1, 25200, 22) =
8 corner coords + 1 confidence (sigmoid) + 4 colour + 9 genre.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import os
from typing import Sequence

import cv2
import numpy as np

from autoaim_tuning import FieldTuning, TuningFile, deployment_field_tuning

# --- constants that must match the training environment --------------------------------
ARMOR_W, ARMOR_H = 0.135, 0.125
RING_R = 0.3205
N_ARMOR, PLATE_FEATURE_DIM = 4, 10
OBS_BASE, OBS_FIFO = 7, 5
OBS_DIM = OBS_BASE + PLATE_FEATURE_DIM * N_ARMOR + 3
FIRE_COOLDOWN_S = 0.1
MISALIGNED_FIRE_DEG = 3.0
GRAVITY = 9.81
SCORE_THRESHOLD = 0.25
NMS_THRESHOLD = 0.45


@dataclass
class CameraModel:
    fx: float = 550.0
    fy: float = 550.0
    cx: float = 320.0
    cy: float = 320.0
    distortion: np.ndarray = field(default_factory=lambda: np.zeros(5))


@dataclass
class Detection:
    corners: np.ndarray          # (4, 2) image pixels, order lt, lb, rb, rt
    score: float
    colour: str = "unknown"
    genre: str = "unknown"


@dataclass
class PlateTrack:
    """One armour plate in a fixed world frame, metres."""

    position: np.ndarray         # +x fwd, +y left, +z up
    velocity: np.ndarray
    stamp: float
    age: float = 0.0             # seconds since the last real detection
    seen: bool = False
    measurement: np.ndarray | None = None
    measurement_stamp: float | None = None


@dataclass
class Command:
    yaw_rate: float
    pitch_rate: float
    fire: bool
    tracking: bool
    slots_seen: int
    debug: dict = field(default_factory=dict)


def sigmoid(x: np.ndarray) -> np.ndarray:
    return np.exp(-np.logaddexp(0.0, -np.asarray(x, dtype=np.float64)))


def nms(boxes: np.ndarray, scores: np.ndarray, thr: float) -> list[int]:
    order = scores.argsort()[::-1]
    keep: list[int] = []
    while order.size > 0:
        i = int(order[0])
        keep.append(i)
        if order.size == 1:
            break
        rest = order[1:]
        x1 = np.maximum(boxes[i, 0], boxes[rest, 0])
        y1 = np.maximum(boxes[i, 1], boxes[rest, 1])
        x2 = np.minimum(boxes[i, 2], boxes[rest, 2])
        y2 = np.minimum(boxes[i, 3], boxes[rest, 3])
        inter = np.clip(x2 - x1, 0, None) * np.clip(y2 - y1, 0, None)
        ai = (boxes[i, 2] - boxes[i, 0]) * (boxes[i, 3] - boxes[i, 1])
        ar = (boxes[rest, 2] - boxes[rest, 0]) * (boxes[rest, 3] - boxes[rest, 1])
        iou = inter / np.maximum(ai + ar - inter, 1e-6)
        order = rest[iou <= thr]
    return keep


def decode_detections(out: np.ndarray, conf_thr: float = SCORE_THRESHOLD,
                      nms_thr: float = NMS_THRESHOLD) -> list[Detection]:
    """(25200, 22) raw output -> detections (corners in the 640x640 input space)."""

    out = np.asarray(out)
    if out.ndim != 2 or out.shape[1] != 22:
        raise ValueError("detector output must have shape (N, 22)")
    conf = sigmoid(out[:, 8])
    cand = np.where((conf > conf_thr) & np.isfinite(out).all(axis=1))[0]
    if cand.size == 0:
        return []
    corners = out[cand][:, :8].reshape(-1, 4, 2)
    boxes = np.stack([corners[:, :, 0].min(1), corners[:, :, 1].min(1),
                      corners[:, :, 0].max(1), corners[:, :, 1].max(1)], axis=1)
    colours = ["blue", "red", "dark", "mix"]
    genres = ["sentry", "hero", "engineer", "infantry_3", "infantry_4", "infantry_5", "outpost",
              "base_small", "base_large"]
    out_dets = []
    for k in nms(boxes, conf[cand], nms_thr):
        idx = int(cand[k])
        out_dets.append(Detection(corners[k], float(conf[idx]),
                                  colours[int(np.argmax(out[idx, 9:13]))],
                                  genres[int(np.argmax(out[idx, 13:22]))]))
    return out_dets


class AutoAimPipeline:
    """Camera frame in, gimbal command out.  Drop-in for a 25-100 Hz control loop."""

    def __init__(self, detector_onnx: str | None, policy_onnx: str | None,
                 camera: CameraModel | None = None, bullet_speed: float = 25.0,
                 yaw_rate_max: float = 2.4, pitch_rate_max: float = 1.75,
                 latency_s: float = 0.06, hold_s: float = 0.8,
                 tracker_gain: float = 0.5, mount_rotation: np.ndarray | None = None,
                 episode_seconds: float = 6.0, fresh_s: float = 0.2,
                 tuning_file: str | os.PathLike | None = None,
                 tuning_defaults: FieldTuning | None = None) -> None:
        for name, value in (("bullet_speed", bullet_speed), ("yaw_rate_max", yaw_rate_max),
                            ("pitch_rate_max", pitch_rate_max), ("hold_s", hold_s),
                            ("episode_seconds", episode_seconds), ("fresh_s", fresh_s)):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if not math.isfinite(latency_s) or latency_s < 0:
            raise ValueError("latency_s must be finite and nonnegative")
        if not math.isfinite(tracker_gain) or not 0 < tracker_gain <= 1:
            raise ValueError("tracker_gain must be in (0, 1]")
        if detector_onnx or policy_onnx:
            import onnxruntime as ort

        self.camera = camera or CameraModel()
        self.detector = (ort.InferenceSession(detector_onnx, providers=["CPUExecutionProvider"])
                         if detector_onnx else None)
        self.policy = (ort.InferenceSession(policy_onnx, providers=["CPUExecutionProvider"])
                       if policy_onnx else None)
        self.bullet_speed = bullet_speed
        self.yaw_rate_max, self.pitch_rate_max = yaw_rate_max, pitch_rate_max
        self.latency_s, self.hold_s, self.gain = latency_s, hold_s, tracker_gain
        self.episode_seconds, self.fresh_s = episode_seconds, fresh_s
        # mount rotation: detector/camera frame (x right, y down, z fwd) -> bore frame
        self.mount = mount_rotation if mount_rotation is not None else np.array(
            [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
        self.model_points = np.array([
            [-ARMOR_W / 2, -ARMOR_H / 2, 0.0],
            [-ARMOR_W / 2, +ARMOR_H / 2, 0.0],
            [+ARMOR_W / 2, +ARMOR_H / 2, 0.0],
            [+ARMOR_W / 2, -ARMOR_H / 2, 0.0],
        ], dtype=np.float64)
        self.tracks = [PlateTrack(np.zeros(3), np.zeros(3), 0.0) for _ in range(N_ARMOR)]
        self.omega = 0.0
        self.fifo: list[np.ndarray] = []
        self.fire_timer = 0.0
        self.last_action = np.zeros(3)
        self.t0 = None
        self._last_t = None
        self._tracks_t = None
        self._frame_t = None
        # Field tuning (goal 30): the knobs a range session adjusts without a restart.  The
        # constructor's own arguments seed the defaults, so an explicit yaw_rate_max still wins over
        # FieldTuning's; when a tuning file is given, the file is the source of truth and the pipeline
        # re-reads it (hot reload) instead of needing a new process on every trim change.
        default = tuning_defaults or FieldTuning(
            bullet_speed_mps=float(bullet_speed), hold_s=float(hold_s), fresh_s=float(fresh_s),
            max_yaw_rate=float(yaw_rate_max), max_pitch_rate=float(pitch_rate_max))
        self._tuning_store = TuningFile(tuning_file, default) if tuning_file is not None else None
        self.tuning = self._tuning_store.get() if self._tuning_store is not None else default
        self._adopt(self.tuning)

    # -- field tuning ---------------------------------------------------------------------
    @classmethod
    def from_deployment_config(cls, detector_onnx: str | None = None, policy_onnx: str | None = None,
                               config_path: str | os.PathLike | None = None,
                               tuning_file: str | os.PathLike | None = None,
                               **kwargs) -> "AutoAimPipeline":
        """Build a pipeline whose field tuning comes from ``configs/deployment.yaml``.

        The yaml declares the tuning module, the hot-reload file and all eleven defaults; until this
        existed nothing consumed that block, so editing it changed nothing (the same defect
        ``deployment/safety.load_limits`` fixed for the safety limits).  ``tuning_file`` overrides the
        declared path, which is how a test or a dry run points it somewhere writable.
        """

        defaults, declared = deployment_field_tuning(config_path)
        return cls(detector_onnx, policy_onnx, tuning_file=tuning_file or declared,
                   tuning_defaults=defaults, **kwargs)

    def _adopt(self, tuning: FieldTuning) -> None:
        """Copy a validated tuning set onto the attributes the hot paths read."""

        self.bullet_speed = float(tuning.bullet_speed_mps)
        self.yaw_rate_max = float(tuning.max_yaw_rate)
        self.pitch_rate_max = float(tuning.max_pitch_rate)
        self.hold_s = float(tuning.hold_s)
        self.fresh_s = float(tuning.fresh_s)
        self.fire_cooldown_s = float(tuning.fire_cooldown_s)
        self.fire_angle_tol_deg = float(tuning.fire_angle_tol_deg)
        self.lead_time_scale = float(tuning.lead_time_scale)
        self.policy_rate_scale = float(tuning.policy_rate_scale)
        self.aim_bias_yaw_rad, self.aim_bias_pitch_rad = tuning.aim_bias_rad()

    def set_tuning(self, **changes: float) -> FieldTuning:
        """Validate, apply (and persist, when a tuning file is in use) one or more knobs."""

        if self._tuning_store is not None:
            self.tuning = self._tuning_store.set(**changes)
        else:
            self.tuning = self.tuning.apply(**changes)
        self._adopt(self.tuning)
        return self.tuning

    def _sync_tuning(self) -> None:
        """Pick up an edit made to the tuning file by another process (the CLI)."""

        if self._tuning_store is None:
            return
        latest = self._tuning_store.get()
        if latest != self.tuning:
            self.tuning = latest
            self._adopt(latest)

    # -- detector ------------------------------------------------------------------------
    def detect(self, image_bgr: np.ndarray) -> list[Detection]:
        if self.detector is None or image_bgr is None:
            return []
        if image_bgr.ndim != 3 or image_bgr.shape[2] != 3 or image_bgr.dtype != np.uint8:
            raise ValueError("detector image must be HWC uint8 BGR")
        h, w = image_bgr.shape[:2]
        if min(h, w) == 0:
            raise ValueError("detector image cannot be empty")
        scale = 640.0 / max(h, w)
        resized = cv2.resize(image_bgr, (int(round(w * scale)), int(round(h * scale))))
        canvas = np.zeros((640, 640, 3), dtype=np.uint8)
        canvas[:resized.shape[0], :resized.shape[1]] = resized
        meta = self.detector.get_inputs()[0]
        dtype = {"tensor(float)": np.float32, "tensor(float16)": np.float16}.get(meta.type)
        if dtype is None or list(meta.shape) != [1, 3, 640, 640]:
            raise ValueError("expected raw Shenzhen NCHW 640 float/float16 detector")
        tensor = np.ascontiguousarray(
            np.transpose(canvas[..., ::-1].astype(np.float32) / 255.0, (2, 0, 1))[None],
            dtype=dtype)
        out = self.detector.run(None, {meta.name: tensor})[0][0]
        dets = decode_detections(out)
        for d in dets:                       # letterbox -> original pixels
            d.corners = d.corners / scale
        return dets

    # -- pose ----------------------------------------------------------------------------
    def solve_plate(self, det: Detection) -> np.ndarray:
        """PnP a detection into the bore frame (metres)."""

        corners = np.asarray(det.corners, dtype=np.float64)
        if corners.shape != (4, 2) or not np.isfinite(corners).all():
            return np.full(3, np.nan)
        if abs(cv2.contourArea(corners.astype(np.float32))) < 1e-6:
            return np.full(3, np.nan)
        ok, rvec, tvec = cv2.solvePnP(self.model_points, corners,
                                      np.array([[self.camera.fx, 0, self.camera.cx],
                                                [0, self.camera.fy, self.camera.cy],
                                                [0, 0, 1.0]]), self.camera.distortion,
                                      flags=cv2.SOLVEPNP_IPPE)
        if not ok or not np.isfinite(tvec).all() or tvec[2, 0] <= 0:
            return np.full(3, np.nan)
        return self.mount @ tvec.flatten()

    # -- tracker -------------------------------------------------------------------------
    def update_tracks(self, positions: Sequence[np.ndarray], t: float) -> None:
        """Consume a NEW set of world-frame positions at its capture timestamp.

        Repeated/out-of-order frames never refresh track age. Control ticks must use
        command(), not re-submit the previous detection as a new measurement.
        """
        if not math.isfinite(t):
            raise ValueError("measurement timestamp must be finite")
        if self._tracks_t is not None and t <= self._tracks_t:
            return
        self._tracks_t = t
        for tr in self.tracks:
            dt = max(t - tr.stamp, 0.0) if tr.seen else 0.0
            tr.age += dt
            tr.position = tr.position + tr.velocity * dt
            tr.stamp = t
            if tr.age >= self.hold_s:
                tr.seen = False
        used = set()
        for pos in positions:
            pos = np.asarray(pos, dtype=np.float64)
            if pos.shape != (3,) or not np.all(np.isfinite(pos)):
                continue
            best, best_d = -1, 0.25                      # 25 cm association gate
            for i, tr in enumerate(self.tracks):
                if i in used or not tr.seen:
                    continue
                d = float(np.linalg.norm(tr.position - pos))
                if d < best_d:
                    best, best_d = i, d
            if best < 0:                                 # new plate -> first free slot
                free = [i for i in range(N_ARMOR) if i not in used and not self.tracks[i].seen]
                if not free:
                    continue
                best = free[0]
                self.tracks[best].position = pos.copy()
                self.tracks[best].velocity = np.zeros(3)
                self.tracks[best].age = 0.0
                self.tracks[best].seen = True
            else:
                tr = self.tracks[best]
                tr.position = tr.position + self.gain * (pos - tr.position)
                if tr.measurement_stamp is not None:
                    dt = t - tr.measurement_stamp
                    measured_velocity = (pos - tr.measurement) / dt
                    tr.velocity += self.gain * (measured_velocity - tr.velocity)
                tr.age = 0.0
                tr.seen = True
            self.tracks[best].measurement = pos.copy()
            self.tracks[best].measurement_stamp = t
            used.add(best)
        # ring rotation rate from the tangential motion about the plate centroid
        seen = [tr for tr in self.tracks if tr.seen and tr.age < self.hold_s]
        self.omega = 0.0
        if len(seen) >= 2:
            centre = np.mean([tr.position for tr in seen], axis=0)
            rates = []
            for tr in seen:
                r = tr.position - centre
                r2 = float(r[0] ** 2 + r[1] ** 2)
                if r2 > 1e-6:
                    rates.append((r[0] * tr.velocity[1] - r[1] * tr.velocity[0]) / r2)
            if rates:
                self.omega = float(np.mean(rates))

    # -- observation ---------------------------------------------------------------------
    def build_obs(self, t: float, yaw: float, pitch: float, yaw_rate: float = 0.0,
                  pitch_rate: float = 0.0) -> np.ndarray:
        elapsed = t - (self.t0 if self.t0 is not None else t)
        base = np.array([yaw, pitch, yaw_rate, pitch_rate, self.fire_timer,
                         np.clip(elapsed / self.episode_seconds, 0., 1.),
                         float(self.tracking_at(t))])
        feats = np.zeros((N_ARMOR, PLATE_FEATURE_DIM))
        cy, sy = math.cos(yaw), math.sin(yaw)
        world_to_yaw = np.array([[cy, sy, 0.], [-sy, cy, 0.], [0., 0., 1.]])
        for i, tr in enumerate(self.tracks):
            age = tr.age + max(t - tr.stamp, 0.)
            visible = tr.seen and age < self.hold_s
            if not visible:
                continue
            position = tr.position + tr.velocity * max(t - tr.stamp, 0.)
            p = world_to_yaw @ position
            rng = float(np.linalg.norm(p))
            if rng < 1e-3:
                continue
            rho = math.hypot(p[0], p[1])
            az = math.atan2(p[1], p[0])
            el = math.atan2(p[2], rho) - pitch
            # the predicted flight time is what the lead (and the gravity drop) scales with, so it is
            # the knob for "the group lands short/long" on the range
            flight = (rng / max(self.bullet_speed, 1e-3) + self.latency_s) * self.lead_time_scale
            lead = world_to_yaw @ self.lead_point(position, tr.velocity, flight)
            lead_az = math.atan2(lead[1], lead[0])
            lead_el = math.atan2(lead[2], math.hypot(lead[0], lead[1])) - pitch
            # a positive yaw bias means "aim further left", so the commanded aim point moves right in
            # the observation; same sign convention the tuning CLI documents
            lead_az -= self.aim_bias_yaw_rad
            lead_el -= self.aim_bias_pitch_rad
            v = world_to_yaw @ tr.velocity
            range_rate = float(np.dot(v, p) / rng)
            az_rate = (p[0] * v[1] - p[1] * v[0]) / max(rho ** 2, 1e-6) - yaw_rate
            el_rate = ((v[2] * rho ** 2 - p[2] * (v[0] * p[0] + v[1] * p[1]))
                       / max(rho * (rho ** 2 + p[2] ** 2), 1e-6) - pitch_rate)
            feats[i] = [1.0, az, el, rng * 0.1, range_rate * 0.1,
                        float(np.clip(az_rate, -20, 20)), float(np.clip(el_rate, -20, 20)),
                        min(age, 1.0), lead_az, lead_el]
        return np.concatenate([base, feats.reshape(-1), self.last_action])

    def lead_point(self, position: np.ndarray, velocity: np.ndarray, flight: float) -> np.ndarray:
        """Constant-velocity lead plus gravity; NOT the simulator's ring oracle.

        A single plate does not identify the robot centre. The old code rotated
        (0, 0, z) about z, doing nothing while claiming ring compensation. A causal
        centre/rotation estimator is still required before claiming sim2real parity.
        """
        lead = position + velocity * flight
        lead[2] += 0.5 * GRAVITY * flight * flight
        return lead

    @property
    def tracking(self) -> bool:
        return any(tr.seen and tr.age < self.hold_s for tr in self.tracks)

    def tracking_at(self, t: float) -> bool:
        return any(tr.seen and tr.age + max(t - tr.stamp, 0.) < self.hold_s
                   for tr in self.tracks)

    def observe_positions(self, positions: Sequence[np.ndarray], t: float,
                          yaw: float, pitch: float) -> None:
        """Accept one capture-time PnP frame in bore coordinates, without a detector.

        Capture pose is required: reusing today's gimbal pose for yesterday's frame
        fabricates target motion. Positions use metres; pitch is positive UP.
        """
        if not all(math.isfinite(v) for v in (t, yaw, pitch)):
            raise ValueError("capture timestamp and pose must be finite")
        cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
        bore_to_world = np.array([[cy*cp, -sy, -cy*sp], [sy*cp, cy, -sy*sp], [sp, 0., cp]])
        if self._frame_t is not None and t <= self._frame_t:
            return
        self.update_tracks([bore_to_world @ np.asarray(p) for p in positions], t)
        self._frame_t = t

    # -- policy --------------------------------------------------------------------------
    def update(self, image_bgr: np.ndarray | None, t: float, yaw: float, pitch: float,
               yaw_rate: float = 0.0, pitch_rate: float = 0.0,
               detections: Sequence[Detection] | None = None) -> Command:
        """Synchronous convenience path: one new image per invocation.

        For asynchronous perception call observe_positions once per new frame and
        command once per control tick; never replay cached detections through update.
        """
        if not all(math.isfinite(v) for v in (t, yaw, pitch, yaw_rate, pitch_rate)):
            return self.command(t, yaw, pitch, yaw_rate, pitch_rate)
        dets = list(detections) if detections is not None else self.detect(image_bgr)
        self.observe_positions([self.solve_plate(d) for d in dets], t, yaw, pitch)
        cmd = self.command(t, yaw, pitch, yaw_rate, pitch_rate)
        cmd.debug["detections"] = len(dets)
        return cmd

    def _aim_error_deg(self, t: float, yaw: float) -> float:
        """Angle between the bore at the current gimbal angles and the commanded aim point.

        The twin gates the trigger on exactly this ("fire only when the bore is within 3 deg of the aim
        direction", ``sim2sim_eval``), and ``MISALIGNED_FIRE_DEG`` has sat in this file unused since it
        was added -- the gate was never wired to it.  The superelevation a shot needs counts as error
        here, which is the point: the trigger waits until the gimbal is actually on the aim point.
        """

        newest = None
        for track in self.tracks:
            if track.seen and (newest is None or track.stamp > newest.stamp):
                newest = track
        if newest is None:
            return float("inf")
        elapsed = max(t - newest.stamp, 0.0)
        if newest.age + elapsed >= self.hold_s:
            return float("inf")
        position = newest.position + newest.velocity * elapsed
        rng = float(np.linalg.norm(position))
        if rng < 1e-3:
            return float("inf")
        flight = (rng / max(self.bullet_speed, 1e-3) + self.latency_s) * self.lead_time_scale
        aim = self.lead_point(position, newest.velocity, flight)
        cy, sy = math.cos(yaw), math.sin(yaw)
        world_to_yaw = np.array([[cy, sy, 0.0], [-sy, cy, 0.0], [0.0, 0.0, 1.0]])
        bore = world_to_yaw @ aim
        return math.degrees(math.atan2(math.hypot(bore[1], bore[2]), max(float(bore[0]), 1e-9)))
    def command(self, t: float, yaw: float, pitch: float, yaw_rate: float = 0.0,
                pitch_rate: float = 0.0) -> Command:
        """Run only the policy. No capture, detector, or ROS/hardware I/O here."""
        if (not all(math.isfinite(v) for v in (t, yaw, pitch, yaw_rate, pitch_rate))
                or (self._last_t is not None and t <= self._last_t)
                or (self._tracks_t is not None and t < self._tracks_t)):
            self.last_action = np.zeros(3)
            self.fifo.clear()
            return Command(0., 0., False, False, 0, {"reason": "invalid_feedback_or_time"})
        if self.t0 is None:
            self.t0 = t
        dt = t - self._last_t if self._last_t is not None else 0.0
        self._last_t = t
        self._sync_tuning()                    # pick up a trim edited from the CLI, no restart
        self.fire_timer = max(0.0, self.fire_timer - dt)
        obs = self.build_obs(t, yaw, pitch, yaw_rate, pitch_rate)
        if not np.isfinite(obs).all():
            self.fifo.clear()
            self.last_action = np.zeros(3)
            return Command(0., 0., False, False, 0, {"reason": "invalid_observation"})
        self.fifo.append(obs)
        while len(self.fifo) < OBS_FIFO:
            self.fifo.insert(0, obs.copy())
        self.fifo = self.fifo[-OBS_FIFO:]
        packet = np.concatenate(self.fifo)[None].astype(np.float32)
        if self.policy is None:                       # detector/tracker-only mode (tests, dry runs)
            action = np.zeros(3)
        else:
            action = np.asarray(self.policy.run(
                None, {self.policy.get_inputs()[0].name: packet})[0][0], dtype=np.float64)
        valid_action = action.shape == (3,) and np.isfinite(action).all()
        tracking = self.tracking_at(t)
        fresh = any(tr.seen and tr.age + max(t - tr.stamp, 0.) < self.fresh_s
                    for tr in self.tracks)
        if not valid_action or not tracking or not fresh:
            action = np.zeros(3)
        else:
            action = np.clip(action, -1., 1.)
        aim_error_deg = self._aim_error_deg(t, yaw)
        yaw_cmd = float(np.clip(float(action[0]) * self.yaw_rate_max * self.policy_rate_scale,
                                -self.yaw_rate_max, self.yaw_rate_max))
        pitch_cmd = float(np.clip(float(action[1]) * self.pitch_rate_max * self.policy_rate_scale,
                                  -self.pitch_rate_max, self.pitch_rate_max))
        fire = (bool(action[2] > 0.0) and tracking and fresh and self.fire_timer <= 0.0
                and aim_error_deg <= self.fire_angle_tol_deg)
        if fire:
            self.fire_timer = self.fire_cooldown_s
        self.last_action = action
        return Command(yaw_cmd, pitch_cmd, fire, tracking,
                       sum(1 for tr in self.tracks
                           if tr.seen and tr.age + max(t - tr.stamp, 0.) < self.hold_s),
                       {"omega": self.omega, "fresh": fresh, "valid_action": bool(valid_action),
                        "aim_error_deg": aim_error_deg,
                        "fire_angle_tol_deg": self.fire_angle_tol_deg})
