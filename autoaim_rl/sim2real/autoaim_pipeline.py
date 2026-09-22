r"""YOLO + RL auto-aim inference chain (camera -> detector -> PnP -> tracker -> policy -> command).

This is the deployment half of the auto-aim work: an existing (pretrained, *not* retrained) armour
detector supplies the detections, and the RL policy trained in Isaac Lab turns them into gimbal rate
commands plus a trigger.  Everything here mirrors the training-time semantics in
``isaac/autoaim/autoaim_vec.py`` -- if a number or a frame convention drifts, the policy silently
sees a different task, so the constants below are duplicated *deliberately* and checked by
``isaac/autoaim/tests/test_autoaim_pipeline.py``.

Frame conventions
  * detector/camera: OpenCV pinhole, +z forward, +x right, +y down;
  * policy/bore frame: +x forward, +y left, +z up, origin at the muzzle, aligned with the bore
    (the camera is assumed rigidly bore-aligned; a fixed mount rotation can be supplied).

Detector I/O follows the reference implementation exactly (refs/rmcs_auto_aim_v2
src/module/detector/models/shenzhen.hpp): the tensor handed to onnxruntime is NHWC uint8 **BGR**
(the model itself converts BGR->RGB and scales by 1/255) and the output is (1, 25200, 22) =
8 corner coords + 1 confidence (sigmoid) + 4 colour + 9 genre.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Sequence

import cv2
import numpy as np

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
    """One armour plate as the policy's observation slot (bore frame, metres)."""

    position: np.ndarray         # +x fwd, +y left, +z up
    velocity: np.ndarray
    stamp: float
    age: float = 0.0             # seconds since the last real detection
    seen: bool = False


@dataclass
class Command:
    yaw_rate: float
    pitch_rate: float
    fire: bool
    tracking: bool
    slots_seen: int
    debug: dict = field(default_factory=dict)


def sigmoid(x: np.ndarray) -> np.ndarray:
    return 1.0 / (1.0 + np.exp(-x))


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

    conf = sigmoid(out[:, 8])
    cand = np.where(conf > conf_thr)[0]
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
                 tracker_gain: float = 0.5, mount_rotation: np.ndarray | None = None) -> None:
        import onnxruntime as ort

        self.camera = camera or CameraModel()
        self.detector = (ort.InferenceSession(detector_onnx, providers=["CPUExecutionProvider"])
                         if detector_onnx else None)
        self.policy = (ort.InferenceSession(policy_onnx, providers=["CPUExecutionProvider"])
                       if policy_onnx else None)
        self.bullet_speed = bullet_speed
        self.yaw_rate_max, self.pitch_rate_max = yaw_rate_max, pitch_rate_max
        self.latency_s, self.hold_s, self.gain = latency_s, hold_s, tracker_gain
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

    # -- detector ------------------------------------------------------------------------
    def detect(self, image_bgr: np.ndarray) -> list[Detection]:
        if self.detector is None:
            return []
        h, w = image_bgr.shape[:2]
        scale = 640.0 / max(h, w)
        resized = cv2.resize(image_bgr, (int(round(w * scale)), int(round(h * scale))))
        canvas = np.zeros((640, 640, 3), dtype=np.uint8)
        canvas[:resized.shape[0], :resized.shape[1]] = resized
        tensor = np.transpose(canvas.astype(np.float32) / 255.0, (2, 0, 1))[None]
        out = self.detector.run(None, {self.detector.get_inputs()[0].name: tensor})[0][0]
        dets = decode_detections(out)
        for d in dets:                       # letterbox -> original pixels
            d.corners = d.corners / scale
        return dets

    # -- pose ----------------------------------------------------------------------------
    def solve_plate(self, det: Detection) -> np.ndarray:
        """PnP a detection into the bore frame (metres)."""

        ok, rvec, tvec = cv2.solvePnP(self.model_points, det.corners.astype(np.float64),
                                      np.array([[self.camera.fx, 0, self.camera.cx],
                                                [0, self.camera.fy, self.camera.cy],
                                                [0, 0, 1.0]]), self.camera.distortion,
                                      flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            return np.full(3, np.nan)
        return self.mount @ tvec.flatten()

    # -- tracker -------------------------------------------------------------------------
    def update_tracks(self, positions: Sequence[np.ndarray], t: float) -> None:
        for tr in self.tracks:
            tr.age += (t - tr.stamp) if tr.stamp else 0.0
            tr.stamp = t
            tr.position = tr.position + tr.velocity * max(t - tr.stamp, 0.0)
        used = set()
        for pos in positions:
            if not np.all(np.isfinite(pos)):
                continue
            best, best_d = -1, 0.25                      # 25 cm association gate
            for i, tr in enumerate(self.tracks):
                if i in used or not tr.seen:
                    continue
                d = float(np.linalg.norm(tr.position - pos))
                if d < best_d:
                    best, best_d = i, d
            if best < 0:                                 # new plate -> first free slot
                free = [i for i in range(N_ARMOR) if i not in used]
                if not free:
                    continue
                best = free[0]
                self.tracks[best].position = pos
                self.tracks[best].velocity = np.zeros(3)
                self.tracks[best].age = 0.0
                self.tracks[best].seen = True
            else:
                tr = self.tracks[best]
                prev, dt = tr.position.copy(), max(t - tr.stamp, 1e-3)
                tr.position = tr.position + self.gain * (pos - tr.position)
                tr.velocity = tr.velocity + self.gain * ((tr.position - prev) / dt - tr.velocity)
                tr.age = 0.0
                tr.seen = True
            used.add(best)
        # ring rotation rate from the tangential motion about the plate centroid
        seen = [tr for tr in self.tracks if tr.seen and tr.age < self.hold_s]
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
        base = np.array([yaw, pitch, yaw_rate, pitch_rate, self.fire_timer,
                         (t - (self.t0 if self.t0 is not None else t)), float(self.tracking)])
        feats = np.zeros((N_ARMOR, PLATE_FEATURE_DIM))
        for i, tr in enumerate(self.tracks):
            visible = tr.seen and tr.age < self.hold_s
            if not visible:
                continue
            rng = float(np.linalg.norm(tr.position))
            if rng < 1e-3:
                continue
            rho = math.hypot(tr.position[0], tr.position[1])
            az = math.atan2(tr.position[1], tr.position[0])
            el = math.atan2(tr.position[2], rho) - pitch
            flight = rng / max(self.bullet_speed, 1e-3) + self.latency_s
            lead = self.lead_point(tr.position, tr.velocity, flight)
            lead_az = math.atan2(lead[1], lead[0])
            lead_el = math.atan2(lead[2], math.hypot(lead[0], lead[1])) - pitch
            v = tr.velocity
            range_rate = float(np.dot(v, tr.position) / rng)
            az_rate = (tr.position[0] * v[1] - tr.position[1] * v[0]) / max(rho ** 2, 1e-6) - yaw_rate
            el_rate = ((v[2] * rho ** 2 - tr.position[2] * (v[0] * tr.position[0]
                       + v[1] * tr.position[1]) / max(rho, 1e-6))
                       / max(rho ** 2 + tr.position[2] ** 2, 1e-6) - pitch_rate)
            feats[i] = [1.0, az, el, rng * 0.1, range_rate * 0.1,
                        float(np.clip(az_rate, -20, 20)), float(np.clip(el_rate, -20, 20)),
                        min(tr.age, 1.0), lead_az, lead_el]
        return np.concatenate([base, feats.reshape(-1), self.last_action])

    def lead_point(self, position: np.ndarray, velocity: np.ndarray, flight: float) -> np.ndarray:
        """Ballistic lead: rotate the plate about the ring's vertical axis, then add the drop."""

        centre = np.array([position[0], position[1], 0.0])
        r = position - centre
        ang = self.omega * flight
        c, s = math.cos(ang), math.sin(ang)
        rotated = np.array([r[0] * c - r[1] * s, r[0] * s + r[1] * c, r[2]])
        lead = centre + rotated + velocity * flight
        lead[2] += 0.5 * GRAVITY * flight * flight
        return lead

    @property
    def tracking(self) -> bool:
        return any(tr.seen and tr.age < self.hold_s for tr in self.tracks)

    # -- policy --------------------------------------------------------------------------
    def update(self, image_bgr: np.ndarray | None, t: float, yaw: float, pitch: float,
               yaw_rate: float = 0.0, pitch_rate: float = 0.0,
               detections: Sequence[Detection] | None = None) -> Command:
        if self.t0 is None:
            self.t0 = t
        dt = max(t - self._last_t, 1e-3) if getattr(self, "_last_t", None) else 0.01
        self._last_t = t
        self.fire_timer = max(0.0, self.fire_timer - dt)
        dets = list(detections) if detections is not None else self.detect(image_bgr)
        self.update_tracks([self.solve_plate(d) for d in dets], t)
        obs = self.build_obs(t, yaw, pitch, yaw_rate, pitch_rate)
        self.fifo.append(obs)
        while len(self.fifo) < OBS_FIFO:
            self.fifo.insert(0, obs.copy())
        packet = np.concatenate(self.fifo[-OBS_FIFO:])[None].astype(np.float32)
        if self.policy is None:                       # detector/tracker-only mode (tests, dry runs)
            action = np.zeros(3)
        else:
            action = self.policy.run(None, {self.policy.get_inputs()[0].name: packet})[0][0]
            action = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        if not np.all(np.isfinite(action)):
            action = np.zeros(3)
        yaw_cmd = float(action[0]) * self.yaw_rate_max
        pitch_cmd = float(action[1]) * self.pitch_rate_max
        fire = bool(action[2] > 0.0) and self.tracking and self.fire_timer <= 0.0
        if fire:
            self.fire_timer = FIRE_COOLDOWN_S
        self.last_action = action
        return Command(yaw_cmd, pitch_cmd, fire, self.tracking,
                       sum(1 for tr in self.tracks if tr.seen and tr.age < self.hold_s),
                       {"omega": self.omega, "detections": len(dets)})
