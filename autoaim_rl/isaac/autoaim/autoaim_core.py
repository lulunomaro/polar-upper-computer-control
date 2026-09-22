r"""Framework-free core for the RM auto-aim RL task (CPU testable, no Isaac Lab import).

The reference project (Alliance-Algorithm/rmcs_auto_aim_v2) splits the problem into
``detector -> pose estimator -> tracker -> fire control``.  The RL policy trained here replaces the
tracking + fire-control half; the detector/pose estimator is represented by ``PerceptionModel``
(noisy, delayed, sometimes missing measurements), which is the same interface the real system hands
to its fire controller.  Every ballistic number is configurable ("弹道预测可调整").
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Sequence

import numpy as np

GRAVITY_MPS2 = 9.81


@dataclass(frozen=True)
class AutoAimConfig:
    armor_ring_radius_m: float = 0.3205      # reference constant kBaseRadius
    armor_width_m: float = 0.135             # small 17 mm armour plate
    armor_height_m: float = 0.125
    armor_count: int = 4                     # four plates at 90 deg
    armor_center_height_m: float = 0.35
    spin_speed_min_rad_s: float = 2.0
    spin_speed_max_rad_s: float = 14.0
    spin_modulation_hz: float = 0.35
    spin_flip_prob_per_s: float = 0.35
    spin_slew_per_s: float = 4.0
    # Distance to the *nearest armour plate* (the ring centre sits this far plus armor_ring_radius);
    # measured to the plate, not to the ring centre, so "40 cm" means a plate 40 cm from the muzzle.
    target_distance_min_m: float = 0.4
    target_distance_max_m: float = 7.7
    yaw_rate_max_rad_s: float = 10.0         # reference FireController::State::max_yaw_vel
    pitch_rate_max_rad_s: float = 6.0
    yaw_acc_max_rad_s2: float = 200.0        # reference max_yaw_acc
    pitch_acc_max_rad_s2: float = 120.0
    pitch_min_rad: float = math.radians(-20.0)
    pitch_max_rad: float = math.radians(35.0)
    bullet_speed_mps: float = 25.0           # 17 mm, configurable
    bullet_radius_m: float = 0.0085
    drag_coefficient: float = 0.0
    muzzle_offset_m: float = 0.12
    # Height of the gimbal above the floor.  Without it the model implicitly sat the gimbal on the
    # ground, so a plate at 0.35 m needed a 41 deg pitch at 0.4 m range (beyond pitch_max) and was
    # invisible point-blank.  Real mounts sit roughly level with the armour centre.
    muzzle_height_m: float = 0.35
    fire_cooldown_s: float = 0.1
    projectile_ttl_s: float = 3.0
    misaligned_fire_threshold_deg: float = 3.0
    visibility_cos_threshold: float = 0.35
    perception_pos_sigma_m: float = 0.012
    perception_angle_sigma_rad: float = math.radians(0.25)
    perception_latency_s: float = 0.02
    perception_dropout_p: float = 0.02
    hit_reward: float = 10.0
    # Break-even hit rate is |miss| / (hit + |miss|).  With +10/-2 that is 16.7%, so a policy that
    # hits 14% of its shots (exactly what the analytic fire control does) is better off never
    # firing -- and PPO found that: after 200 iterations of fine-tuning it had un-learned the
    # teacher's trigger.  +10/-1 puts the break-even at 9% and keeps the user's "hit -> reward,
    # miss -> penalty" intent.
    miss_penalty: float = -1.0
    aim_error_scale: float = -0.2
    fire_when_misaligned_penalty: float = -1.0
    energy_penalty: float = -0.0005
    time_penalty: float = -0.0005


@dataclass
class ArmorPose:
    position: np.ndarray
    normal: np.ndarray
    index: int


def aim_direction(yaw: float, pitch: float) -> np.ndarray:
    return np.array(
        (math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), math.sin(pitch)),
        dtype=np.float64,
    )


def angles_from_direction(direction: Sequence[float]) -> tuple[float, float]:
    d = np.asarray(direction, dtype=np.float64)
    return math.atan2(d[1], d[0]), math.atan2(d[2], math.hypot(d[0], d[1]))


class RotatingTarget:
    """Four-armour ring rotating irregularly: random base speed, wobble and direction flips."""

    def __init__(self, config: AutoAimConfig, rng: np.random.Generator) -> None:
        self.config = config
        self.rng = rng
        self.origin = np.zeros(3)
        self.angle = 0.0
        self.speed = 0.0
        self._phase = 0.0
        self._amp = 0.0
        self.direction = 1.0
        self.base_speed = 1.0
        self.distance = 5.0
        self.resize()

    def resize(self) -> None:
        cfg = self.config
        # Log-uniform, to match VecAutoAimCore (autoaim_vec.py): 0.4-7.7 m spans more than four
        # octaves, so a linear draw would starve the point-blank regime the policy must handle.
        # A pinned range (min == max) still returns exactly that value, which the unit tests rely on.
        lo, hi = cfg.target_distance_min_m, cfg.target_distance_max_m
        self.distance = float(
            lo if hi <= lo else math.exp(self.rng.uniform(math.log(lo), math.log(hi)))
        )
        self.origin = np.array((self.distance, 0.0, 0.0), dtype=np.float64)
        self.base_speed = float(self.rng.uniform(cfg.spin_speed_min_rad_s, cfg.spin_speed_max_rad_s))
        self.direction = 1.0 if self.rng.random() < 0.75 else -1.0
        self._amp = 0.35 * self.base_speed
        self._phase = float(self.rng.uniform(0.0, 2.0 * math.pi))
        self.angle = float(self.rng.uniform(-math.pi, math.pi))
        self.speed = self.direction * self.base_speed

    def step(self, dt: float) -> None:
        cfg = self.config
        self._phase += 2.0 * math.pi * cfg.spin_modulation_hz * dt
        target_speed = self.direction * (self.base_speed + self._amp * math.sin(self._phase))
        if self.rng.random() < cfg.spin_flip_prob_per_s * dt:
            self.direction *= -1.0
            self.base_speed = float(self.rng.uniform(cfg.spin_speed_min_rad_s, cfg.spin_speed_max_rad_s))
            self._amp = 0.35 * self.base_speed
            self._phase = float(self.rng.uniform(0.0, 2.0 * math.pi))
            target_speed = self.direction * self.base_speed
        self.speed += (target_speed - self.speed) * min(1.0, cfg.spin_slew_per_s * dt)
        self.angle += self.speed * dt

    @property
    def center(self) -> np.ndarray:
        return self.origin + np.array((0.0, 0.0, self.config.armor_center_height_m))

    def armor_poses(self) -> list[ArmorPose]:
        cfg = self.config
        poses = []
        for index in range(cfg.armor_count):
            phi = self.angle + 2.0 * math.pi * index / cfg.armor_count
            normal = np.array((math.cos(phi), math.sin(phi), 0.0))
            poses.append(ArmorPose(self.center + cfg.armor_ring_radius_m * normal, normal, index))
        return poses

    def armor_velocity(self, pose: ArmorPose) -> np.ndarray:
        return np.cross(np.array((0.0, 0.0, self.speed)), pose.position - self.center)


class Gimbal:
    """Yaw/pitch axis with rate + acceleration limits (reference: max_yaw_vel / max_yaw_acc)."""

    def __init__(self, config: AutoAimConfig, yaw: float = 0.0, pitch: float = 0.0) -> None:
        self.config = config
        self.yaw = float(yaw)
        self.pitch = float(pitch)
        self.yaw_rate = 0.0
        self.pitch_rate = 0.0

    def step(self, yaw_rate_cmd: float, pitch_rate_cmd: float, dt: float) -> None:
        cfg = self.config
        yaw_cmd = float(np.clip(yaw_rate_cmd, -cfg.yaw_rate_max_rad_s, cfg.yaw_rate_max_rad_s))
        pitch_cmd = float(np.clip(pitch_rate_cmd, -cfg.pitch_rate_max_rad_s, cfg.pitch_rate_max_rad_s))
        self.yaw_rate += float(
            np.clip(yaw_cmd - self.yaw_rate, -cfg.yaw_acc_max_rad_s2 * dt, cfg.yaw_acc_max_rad_s2 * dt)
        )
        self.pitch_rate += float(
            np.clip(pitch_cmd - self.pitch_rate, -cfg.pitch_acc_max_rad_s2 * dt, cfg.pitch_acc_max_rad_s2 * dt)
        )
        self.yaw += self.yaw_rate * dt
        self.pitch = float(np.clip(self.pitch + self.pitch_rate * dt, cfg.pitch_min_rad, cfg.pitch_max_rad))
        if self.pitch <= cfg.pitch_min_rad or self.pitch >= cfg.pitch_max_rad:
            self.pitch_rate = 0.0

    @property
    def aim_direction(self) -> np.ndarray:
        return aim_direction(self.yaw, self.pitch)

    @property
    def muzzle_position(self) -> np.ndarray:
        return self.aim_direction * self.config.muzzle_offset_m + np.array(
            (0.0, 0.0, self.config.muzzle_height_m))


@dataclass
class Ballistics:
    """Configurable projectile model: flight time, gravity drop, lead solution."""

    config: AutoAimConfig

    def flight_time(self, horizontal_distance_m: float, dz_m: float = 0.0) -> float:
        speed = max(self.config.bullet_speed_mps, 1e-6)
        return math.sqrt(horizontal_distance_m ** 2 + dz_m ** 2) / speed

    def drop(self, flight_time_s: float) -> float:
        drag = self.config.drag_coefficient
        if drag <= 0.0:
            return 0.5 * GRAVITY_MPS2 * flight_time_s ** 2
        return (GRAVITY_MPS2 / (drag * drag)) * (
            math.exp(-drag * flight_time_s) + drag * flight_time_s - 1.0
        )

    def solve_aim_point(
        self,
        muzzle: Sequence[float],
        target_pos: Sequence[float],
        target_vel: Sequence[float],
        iterations: int = 3,
    ) -> np.ndarray:
        """Where to aim *now* so the projectile meets a moving target (lead + drop)."""

        muzzle_arr = np.asarray(muzzle, dtype=np.float64)
        position = np.asarray(target_pos, dtype=np.float64)
        velocity = np.asarray(target_vel, dtype=np.float64)
        aim = position.copy()
        for _ in range(max(1, iterations)):
            to_target = aim - muzzle_arr
            t = self.flight_time(math.hypot(to_target[0], to_target[1]), to_target[2])
            aim = position + velocity * t
            aim = aim.copy()
            aim[2] += self.drop(t)
        return aim

    def aim_angles(self, muzzle: Sequence[float], aim_point: Sequence[float]) -> tuple[float, float]:
        return angles_from_direction(
            np.asarray(aim_point, dtype=np.float64) - np.asarray(muzzle, dtype=np.float64)
        )


@dataclass
class ArmorMeasurement:
    """One plate as reported by the perception stack, in the gimbal frame."""

    index: int
    position_m: np.ndarray
    velocity_mps: np.ndarray
    visible: bool
    stamp_s: float


class PerceptionModel:
    """Detector + PnP + tracker emulation: visibility, noise, latency and dropout."""

    def __init__(self, config: AutoAimConfig, rng: np.random.Generator) -> None:
        self.config = config
        self.rng = rng
        self._history: list[tuple[float, list[ArmorMeasurement]]] = []

    def observe(self, t: float, target: RotatingTarget, gimbal: Gimbal) -> list[ArmorMeasurement]:
        cfg = self.config
        measurements: list[ArmorMeasurement] = []
        for pose in target.armor_poses():
            rel = pose.position - gimbal.muzzle_position
            distance = max(float(np.linalg.norm(rel)), 1e-6)
            facing = float(np.dot(pose.normal, -rel / distance))
            visible = facing > cfg.visibility_cos_threshold and rel[0] > 0.0
            if not visible:
                measurements.append(ArmorMeasurement(pose.index, rel, np.zeros(3), False, t))
                continue
            noisy = rel + self.rng.normal(0.0, cfg.perception_pos_sigma_m, size=3)
            norm = max(float(np.linalg.norm(noisy)), 1e-6)
            tangent = np.cross(noisy / norm, np.array((0.0, 0.0, 1.0)))
            if float(np.linalg.norm(tangent)) > 1e-6:
                tangent /= np.linalg.norm(tangent)
                noisy = noisy + tangent * norm * self.rng.normal(0.0, cfg.perception_angle_sigma_rad)
            dropout = self.rng.random() < cfg.perception_dropout_p
            velocity = target.armor_velocity(pose) + self.rng.normal(0.0, 0.05, size=3)
            measurements.append(ArmorMeasurement(pose.index, noisy, velocity, not dropout, t))
        self._history.append((t, measurements))
        cutoff = t - cfg.perception_latency_s
        while len(self._history) > 2 and self._history[0][0] < cutoff - 0.5:
            self._history.pop(0)
        delayed = measurements
        for stamp, frame in self._history:
            if stamp <= cutoff:
                delayed = frame
        return delayed


@dataclass
class Projectile:
    position: np.ndarray
    velocity: np.ndarray
    age_s: float = 0.0
    alive: bool = True


@dataclass
class StepResult:
    reward: float
    hit: bool
    missed_shot: bool
    shots: int
    hits: int
    aim_error_rad: float
    done: bool = False
    info: dict = field(default_factory=dict)


class AutoAimCore:
    """One auto-aim episode: spinning target, gimbal, projectiles, hit resolution and reward."""

    def __init__(self, config: AutoAimConfig | None = None, seed: int = 0) -> None:
        self.config = config or AutoAimConfig()
        self.rng = np.random.default_rng(seed)
        self.ballistics = Ballistics(self.config)
        self.dt_s = 1.0 / 100.0
        self.reset(seed=seed)

    def reset(self, seed: int | None = None) -> None:
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        cfg = self.config
        self.target = RotatingTarget(cfg, self.rng)
        self.gimbal = Gimbal(cfg, yaw=float(self.rng.uniform(-0.4, 0.4)), pitch=0.0)
        self.perception = PerceptionModel(cfg, self.rng)
        self.projectiles: list[Projectile] = []
        self.time_s = 0.0
        self.fire_timer_s = 0.0
        self.shots = 0
        self.hits = 0
        self.misses = 0
        self.last_aim_error_rad = 0.0

    # -- helpers ---------------------------------------------------------------------------
    def predicted_aim_point(self, plate_index: int | None = None) -> np.ndarray:
        """Lead point for one plate (default: the closest one) - tracker + fire-control ground truth."""

        poses = self.target.armor_poses()
        muzzle = self.gimbal.muzzle_position
        if plate_index is None:
            closest = min(poses, key=lambda p: float(np.linalg.norm(p.position - muzzle)))
        else:
            closest = next(p for p in poses if p.index == plate_index)
        return self.ballistics.solve_aim_point(
            muzzle, closest.position, self.target.armor_velocity(closest)
        )

    def aim_error_rad(self) -> float:
        aim = self.predicted_aim_point() - self.gimbal.muzzle_position
        axis = self.gimbal.aim_direction
        cos = float(np.dot(axis, aim) / max(float(np.linalg.norm(aim)), 1e-9))
        return math.acos(max(-1.0, min(1.0, cos)))

    def plate_hit(self, projectile: Projectile) -> int | None:
        """Index of the plate the projectile segment crossed, else ``None``."""

        cfg = self.config
        start = projectile.position - projectile.velocity * self.dt_s
        end = projectile.position
        up = np.array((0.0, 0.0, 1.0))
        for pose in self.target.armor_poses():
            denom = float(np.dot(pose.normal, end - start))
            if abs(denom) < 1e-9:
                continue
            t = float(np.dot(pose.normal, pose.position - start)) / denom
            if not (0.0 <= t <= 1.0):
                continue
            point = start + (end - start) * t
            rel = point - pose.position
            tangent = np.cross(up, pose.normal)
            if float(np.linalg.norm(tangent)) < 1e-9:
                continue
            tangent /= np.linalg.norm(tangent)
            half_w = cfg.armor_width_m / 2.0 + cfg.bullet_radius_m
            half_h = cfg.armor_height_m / 2.0 + cfg.bullet_radius_m
            if abs(float(np.dot(rel, tangent))) <= half_w and abs(float(np.dot(rel, up))) <= half_h:
                return pose.index
        return None

    # -- main loop -------------------------------------------------------------------------
    def step(
        self,
        yaw_rate_cmd: float,
        pitch_rate_cmd: float,
        fire: bool,
        dt: float | None = None,
    ) -> StepResult:
        cfg = self.config
        dt = float(dt if dt is not None else 1.0 / 100.0)
        self.dt_s = dt
        self.time_s += dt
        self.fire_timer_s = max(0.0, self.fire_timer_s - dt)

        self.target.step(dt)
        self.perception.observe(self.time_s, self.target, self.gimbal)
        self.gimbal.step(yaw_rate_cmd, pitch_rate_cmd, dt)

        reward = cfg.time_penalty + cfg.energy_penalty * (
            abs(self.gimbal.yaw_rate) + abs(self.gimbal.pitch_rate)
        )
        shots_now = 0
        if fire and self.fire_timer_s <= 0.0:
            self.projectiles.append(
                Projectile(
                    self.gimbal.muzzle_position.copy(),
                    self.gimbal.aim_direction * cfg.bullet_speed_mps,
                )
            )
            self.fire_timer_s = cfg.fire_cooldown_s
            self.shots += 1
            shots_now = 1

        error = self.aim_error_rad()
        self.last_aim_error_rad = error
        reward += cfg.aim_error_scale * error
        if shots_now and error > math.radians(cfg.misaligned_fire_threshold_deg):
            reward += cfg.fire_when_misaligned_penalty

        hit_this_step = False
        missed_this_step = False
        for projectile in self.projectiles:
            if not projectile.alive:
                continue
            projectile.position = projectile.position + projectile.velocity * dt
            if cfg.drag_coefficient > 0.0:
                projectile.velocity = projectile.velocity * math.exp(-cfg.drag_coefficient * dt)
            projectile.velocity[2] -= GRAVITY_MPS2 * dt
            projectile.age_s += dt
            plate = self.plate_hit(projectile)
            if plate is not None:
                projectile.alive = False
                self.hits += 1
                hit_this_step = True
                reward += cfg.hit_reward
            elif projectile.age_s > cfg.projectile_ttl_s or projectile.position[2] < 0.0:
                projectile.alive = False
                self.misses += 1
                missed_this_step = True
                reward += cfg.miss_penalty
        self.projectiles = [p for p in self.projectiles if p.alive]

        return StepResult(
            reward=float(reward),
            hit=hit_this_step,
            missed_shot=missed_this_step,
            shots=self.shots,
            hits=self.hits,
            aim_error_rad=error,
            info={
                "spin_speed": self.target.speed,
                "distance": float(np.linalg.norm(self.target.center - self.gimbal.muzzle_position)),
                "misses": self.misses,
            },
        )


__all__ = [
    "AutoAimConfig",
    "AutoAimCore",
    "ArmorMeasurement",
    "ArmorPose",
    "Ballistics",
    "Gimbal",
    "GRAVITY_MPS2",
    "PerceptionModel",
    "Projectile",
    "RotatingTarget",
    "StepResult",
    "aim_direction",
    "angles_from_direction",
]
