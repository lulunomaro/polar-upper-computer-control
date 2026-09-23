"""End-to-end dry run (project goal §39 TASK 13).

    Simulator -> Virtual PnP -> Observation -> dummy policy -> Ballistic -> PID -> Gimbal

The point is not to score well -- the policy here is a stand-in -- but to prove the *interfaces*
line up: ground truth in, ``PnPObservation`` out, the shared builder's vector into a policy, a
future hit point into the ballistic solver, yaw/pitch reference into the PID, torque into the
gimbal.  Hits are scored by the **independent** evaluation projectile (``evaluation/projectile.py``),
never by the solver that produced the aim.

The dummy policy is Baseline A from the goal: constant-velocity prediction from the measured
positions (finite-differenced by the policy itself -- allowed, it is the policy's own history) plus
the ballistic solver, with no RL residual.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math

import numpy as np

from ballistic.solver import BallisticSolver
from common.config import load_config
from common.interfaces import GimbalObservation, PnPObservation, ShooterObservation
from common.observations.builder import ObservationBuilder
from control.pid import Gimbal
from evaluation.projectile import simulate_shot
from perception.virtual_pnp import VirtualPnPConfig, VirtualPnPSensor

PID_RATE_HZ = 1000.0          # the STM32 loop (goal §26); the vision/RL loop is slower


@dataclass
class DryRunConfig:
    duration_s: float = 3.0
    control_dt: float = 0.01
    distance_m: float = 5.0
    spin_rad_s: float = 6.0
    ring_radius_m: float = 0.3205
    plate_height_m: float = 0.35
    bullet_speed_mps: float = 25.0
    fire_max_aim_error_deg: float = 3.0        # same gate the deployment config uses
    history_len: int = 4                       # samples kept per armour plate for the fit
    fire_cooldown_s: float = 0.1
    seed: int = 0
    pnp: VirtualPnPConfig = field(default_factory=VirtualPnPConfig)
    armor_size_m: tuple[float, float] = (0.135, 0.125)


def ring_plates(cfg: DryRunConfig, t: float) -> tuple[np.ndarray, np.ndarray]:
    """Plate positions and outward normals of a spinning 4-armour target at time ``t``."""

    centre = np.array([cfg.distance_m, 0.0, cfg.plate_height_m])
    angles = np.array([0.0, 0.5 * math.pi, math.pi, 1.5 * math.pi]) + cfg.spin_rad_s * t
    normals = np.stack([np.cos(angles), np.sin(angles), np.zeros_like(angles)], axis=-1)
    return centre + cfg.ring_radius_m * normals, normals


def _fit_velocity(samples: list[tuple[float, np.ndarray]]) -> np.ndarray | None:
    """Least-squares constant-velocity fit over the policy's own measurement history.

    Two-point differencing of noisy PnP positions is unusable: with ~4 mm of lateral noise and a
    10-35 ms frame spacing the implied velocity noise is ~0.4 m/s, which over a 0.2 s flight is a
    1 deg aim error (measured: 2.3 deg mean tracking error with the difference quotient, see
    PHASE1_2_REPORT).  A straight-line fit over the last few frames is the standard Baseline A fix.
    """

    if len(samples) < 2:
        return None
    t = np.array([s[0] for s in samples], dtype=np.float64)
    p = np.stack([s[1] for s in samples], axis=0)
    t = t - t.mean()
    denom = float(np.sum(t * t))
    if denom <= 1e-12:
        return None
    return (t[:, None] * (p - p.mean(axis=0))).sum(axis=0) / denom


def _point_on_plate(point: np.ndarray, plate: np.ndarray, normal: np.ndarray,
                    size: tuple[float, float], bullet_radius: float) -> bool:
    rel = point - plate
    along = float(rel @ normal)
    tangential = rel - along * normal
    tangent = np.cross([0.0, 0.0, 1.0], normal)
    norm = float(np.linalg.norm(tangent))
    if norm < 1e-9:
        return False
    tangent = tangent / norm
    du = abs(float(tangential @ tangent))
    dv = abs(float(tangential @ np.array([0.0, 0.0, 1.0])))
    return (du <= size[0] * 0.5 + bullet_radius) and (dv <= size[1] * 0.5 + bullet_radius)


def run(cfg: DryRunConfig | None = None) -> dict:
    cfg = cfg or DryRunConfig()
    solver = BallisticSolver(muzzle_offset_m=0.0)
    builder = ObservationBuilder()
    sensor = VirtualPnPSensor(config=cfg.pnp, seed=cfg.seed)
    gimbal = Gimbal.from_config(load_config("robot"))
    gimbal.reset()
    muzzle = np.array([0.0, 0.0, cfg.plate_height_m])
    history: dict[int, list[tuple[float, np.ndarray]]] = {}
    shots = hits = 0
    aim_errors: list[float] = []
    lead_errors: list[float] = []
    intercept_errors: list[float] = []
    ages: list[float] = []
    fire_timer = 0.0
    prev_action = [0.0, 0.0, 0.0, -1.0]
    last_obs_vector = None
    t = 0.0
    steps = int(round(cfg.duration_s / cfg.control_dt))
    for _ in range(steps):
        t += cfg.control_dt
        fire_timer = max(0.0, fire_timer - cfg.control_dt)
        plates, normals = ring_plates(cfg, t)
        yaw, pitch = gimbal.yaw["plant"].angle, gimbal.pitch["plant"].angle
        detections = sensor.step(t, plates, [math.atan2(n[1], n[0]) for n in normals],
                                 yaw, pitch, muzzle_world=muzzle)
        for det in detections:
            history.setdefault(det.armor_id, []).append((det.timestamp, det.position()))
            history[det.armor_id] = history[det.armor_id][-cfg.history_len:]
        target_obs: PnPObservation | None = max(
            detections, key=lambda d: d.confidence, default=None)
        # --- the observation the policy actually sees: built by the shared builder ---------
        placeholder = target_obs or PnPObservation(
            timestamp=t - builder.max_measurement_age_s, target_valid=False, target_id=0,
            armor_id=0, x=0.0, y=0.0, z=0.0, armor_yaw=0.0, confidence=0.0)
        ob_vec = builder.build(
            placeholder,
            GimbalObservation(timestamp=t, yaw=yaw, pitch=pitch, yaw_velocity=0.0,
                              pitch_velocity=0.0, imu_yaw_rate=0.0, imu_pitch_rate=0.0),
            ShooterObservation(cfg.bullet_speed_mps, 0.01), now=t, dt=cfg.control_dt,
            previous_action=prev_action)
        last_obs_vector = ob_vec
        target_valid = ob_vec[builder.field_names.index("target_valid")] > 0.5
        reference_yaw, reference_pitch = yaw, pitch
        predicted_point = None
        if target_obs is not None:
            predicted = target_obs.position()
            past = history.get(target_obs.armor_id, [])
            velocity = _fit_velocity(past)
            if velocity is not None:
                flight = float(np.linalg.norm(predicted - muzzle)) / cfg.bullet_speed_mps
                predicted = predicted + velocity * flight          # Baseline A
            predicted_point = predicted
            ages.append(t - target_obs.timestamp)
            solution = solver.solve(predicted, cfg.bullet_speed_mps, muzzle_position=muzzle)
            if solution.valid:
                reference_yaw, reference_pitch = solution.yaw, solution.pitch
        # the PID runs an order of magnitude faster than this loop
        sub = max(1, int(round(cfg.control_dt * PID_RATE_HZ)))
        for _ in range(sub):
            out = gimbal.step(reference_yaw, reference_pitch, cfg.control_dt / sub)
        bore = np.array([math.cos(out["pitch"]) * math.cos(out["yaw"]),
                         math.cos(out["pitch"]) * math.sin(out["yaw"]),
                         math.sin(out["pitch"])])
        nearest = int(np.argmin(np.linalg.norm(plates - muzzle, axis=1)))
        to_plate = plates[nearest] - muzzle
        aim_error = math.degrees(math.acos(float(np.clip(
            float(np.dot(bore, to_plate / np.linalg.norm(to_plate))), -1.0, 1.0))))
        aim_errors.append(aim_error)
        if predicted_point is not None:
            to_pred = predicted_point - muzzle
            lead_errors.append(math.degrees(math.acos(float(np.clip(
                float(np.dot(bore, to_pred / np.linalg.norm(to_pred))), -1.0, 1.0)))))
        if target_valid and fire_timer <= 0.0 \
                and aim_error <= cfg.fire_max_aim_error_deg:
            shots += 1
            fire_timer = cfg.fire_cooldown_s
            result = simulate_shot(muzzle, out["yaw"], out["pitch"], cfg.bullet_speed_mps,
                                   plates, normals, armor_size=cfg.armor_size_m)
            later, later_normals = ring_plates(cfg, t + result.flight_time)
            intercept_errors.append(float(np.linalg.norm(
                result.impact_point - later[result.plate_index])))
            if result.hit and _point_on_plate(result.impact_point, later[result.plate_index],
                                              later_normals[result.plate_index],
                                              cfg.armor_size_m, 0.0085):
                hits += 1
        prev_action = [0.0, 0.0, 0.0, 1.0 if fire_timer > 0.0 else -1.0]
    return {
        "steps": steps,
        "duration_s": cfg.duration_s,
        "spin_rad_s": cfg.spin_rad_s,
        "shots": shots,
        "hits": hits,
        "hit_rate": (hits / shots) if shots else 0.0,
        "mean_aim_error_deg": float(np.mean(aim_errors)) if aim_errors else float("nan"),
        "p95_aim_error_deg": float(np.percentile(aim_errors, 95)) if aim_errors else float("nan"),
        "mean_aim_error_vs_intercept_deg": (float(np.mean(lead_errors)) if lead_errors
                                            else float("nan")),
        "mean_impact_miss_m": (float(np.mean(intercept_errors)) if intercept_errors
                               else float("nan")),
        "median_impact_miss_m": (float(np.median(intercept_errors)) if intercept_errors
                                 else float("nan")),
        "mean_measurement_age_s": float(np.mean(ages)) if ages else float("nan"),
        "frames_seen": sensor.frames_emitted,
        "frames_dropped": sensor.frames_dropped,
        "observation_dim": builder.obs_dim,
        "observation_finite": bool(last_obs_vector is not None
                                   and np.isfinite(last_obs_vector).all()),
    }
