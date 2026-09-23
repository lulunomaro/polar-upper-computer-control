"""Gimbal PID + plant (project goal §6/§7).

The gains are the ones the team tuned on the real gimbal (``configs/robot.yaml``, copied from
``sentry-rmcs/.../sentry_bringup/config/sentry.yaml``), and the structure is the same as the
firmware: **position loop -> velocity reference -> velocity loop -> torque**, with output clamps
that are *torque* limits, anti-windup clamps on both integrators, and a filtered derivative.

The RL actor never touches this: it hands a future hit point to the ballistic solver, which hands
yaw/pitch references here.  That separation is a hard requirement of the goal (§0.6-§0.9).
"""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class PidGains:
    kp: float
    ki: float
    kd: float
    max_out: float
    max_iout: float
    d_cutoff_hz: float = 50.0        # the firmware filters the derivative; so do we

    def __post_init__(self) -> None:
        for name in ("kp", "ki", "kd", "max_out", "max_iout", "d_cutoff_hz"):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} must be finite and non-negative, got {value!r}")
        if self.max_out <= 0.0:
            raise ValueError("max_out must be positive")


class Pid:
    """One PID with clamped integral, filtered derivative and output limiting."""

    def __init__(self, gains: PidGains) -> None:
        self.g = gains
        self.reset()

    def reset(self) -> None:
        self._i = 0.0
        self._d = 0.0
        self._prev_error: float | None = None

    @property
    def integral(self) -> float:
        return self._i

    def step(self, setpoint: float, measured: float, dt: float) -> float:
        if not math.isfinite(setpoint) or not math.isfinite(measured):
            self.reset()
            return 0.0
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError("dt must be finite and positive")
        error = float(setpoint) - float(measured)
        self._i = max(-self.g.max_iout, min(self.g.max_iout, self._i + self.g.ki * error * dt))
        raw_d = 0.0 if self._prev_error is None else (error - self._prev_error) / dt
        self._prev_error = error
        alpha = math.exp(-2.0 * math.pi * self.g.d_cutoff_hz * dt) if self.g.d_cutoff_hz > 0 else 0.0
        self._d = alpha * self._d + (1.0 - alpha) * raw_d
        out = self.g.kp * error + self._i + self.g.kd * self._d
        return max(-self.g.max_out, min(self.g.max_out, out))


class GimbalAxisPlant:
    """One axis as the firmware sees it: torque in, (angle, rate) out.

    Same form as the training environment's axis model, so PID-tuning conclusions transfer:
    friction and stiction are smooth ``tanh`` terms (a hard ``sign`` chatters at 1 kHz), gravity is
    a constant disturbance on the pitch axis, torque and rate are clamped.
    """

    def __init__(self, inertia_kg_m2: float, friction_nm: float, stiction_nm: float = 0.0,
                 gravity_torque_nm: float = 0.0, torque_limit_nm: float = 1.0,
                 rate_limit_rad_s: float = 3.0, acc_limit_rad_s2: float = 200.0,
                 angle_limit: tuple[float, float] | None = None) -> None:
        if inertia_kg_m2 <= 0.0:
            raise ValueError("inertia must be positive")
        self.J = float(inertia_kg_m2)
        self.friction = float(friction_nm)
        self.stiction = float(stiction_nm)
        self.gravity = float(gravity_torque_nm)
        self.torque_limit = float(torque_limit_nm)
        self.rate_limit = float(rate_limit_rad_s)
        self.acc_limit = float(acc_limit_rad_s2)
        self.angle_limit = angle_limit
        self.reset()

    def reset(self, angle: float = 0.0, rate: float = 0.0) -> None:
        self.angle = float(angle)
        self.rate = float(rate)
        self.torque = 0.0

    def step(self, torque_cmd: float, dt: float) -> tuple[float, float]:
        if not math.isfinite(torque_cmd) or not math.isfinite(dt) or dt <= 0.0:
            raise ValueError("torque_cmd/dt must be finite and dt > 0")
        self.torque = max(-self.torque_limit, min(self.torque_limit, float(torque_cmd)))
        net = (self.torque
               - self.friction * math.tanh(self.rate / 0.05)
               - self.stiction * math.tanh(self.rate / 0.02)
               - self.gravity)
        acc = max(-self.acc_limit, min(self.acc_limit, net / self.J))
        self.rate = max(-self.rate_limit, min(self.rate_limit, self.rate + acc * dt))
        self.angle += self.rate * dt
        if self.angle_limit is not None:
            lo, hi = self.angle_limit
            if self.angle <= lo or self.angle >= hi:
                self.angle = max(lo, min(hi, self.angle))
                self.rate = 0.0
        return self.angle, self.rate


def _gains(robot_cfg: dict, axis: str, key: str) -> PidGains:
    block = robot_cfg["gimbal"][axis][key]
    return PidGains(kp=block["kp"], ki=block["ki"], kd=block["kd"], max_out=block["max_out"],
                    max_iout=block["max_iout"])


class GimbalPid:
    """The position->velocity cascade **without a plant**: feedback comes from the caller.

    This is the one that runs on hardware and inside Isaac Lab -- the plant there is PhysX, and in
    deployment it is the real axis.  ``Gimbal`` below adds the analytic plant for pure-Python
    tests.
    """

    def __init__(self, yaw_pos: PidGains, yaw_vel: PidGains, pitch_pos: PidGains,
                 pitch_vel: PidGains, pitch_gravity_ff_nm: float = 0.0) -> None:
        self.yaw_pos, self.yaw_vel = Pid(yaw_pos), Pid(yaw_vel)
        self.pitch_pos, self.pitch_vel = Pid(pitch_pos), Pid(pitch_vel)
        self.pitch_ff = float(pitch_gravity_ff_nm)

    @classmethod
    def from_config(cls, robot_cfg: dict) -> "GimbalPid":
        return cls(_gains(robot_cfg, "yaw", "angle_pid"), _gains(robot_cfg, "yaw", "velocity_pid"),
                   _gains(robot_cfg, "pitch", "angle_pid"),
                   _gains(robot_cfg, "pitch", "velocity_pid"),
                   float(robot_cfg["dynamics"].get("gravity_torque_pitch_nm", 0.0)))

    def reset(self) -> None:
        for pid in (self.yaw_pos, self.yaw_vel, self.pitch_pos, self.pitch_vel):
            pid.reset()

    def step(self, yaw_ref: float, pitch_ref: float, yaw: float, pitch: float, yaw_rate: float,
             pitch_rate: float, dt: float, yaw_rate_ff: float = 0.0,
             pitch_rate_ff: float = 0.0) -> dict:
        """One tick of the cascade.  ``*_rate_ff`` is the vision chain's LOS-rate feed-forward."""

        yv_ref = self.yaw_pos.step(yaw_ref, yaw, dt) + float(yaw_rate_ff)
        pv_ref = self.pitch_pos.step(pitch_ref, pitch, dt) + float(pitch_rate_ff)
        return {
            "yaw_vel_ref": yv_ref,
            "pitch_vel_ref": pv_ref,
            "yaw_torque": self.yaw_vel.step(yv_ref, yaw_rate, dt),
            "pitch_torque": self.pitch_vel.step(pv_ref, pitch_rate, dt) + self.pitch_ff,
        }


class Gimbal:
    """``GimbalPid`` + the analytic plant, for tests that have no simulator."""

    def __init__(self, yaw_pos: PidGains, yaw_vel: PidGains, yaw_plant: GimbalAxisPlant,
                 pitch_pos: PidGains, pitch_vel: PidGains, pitch_plant: GimbalAxisPlant,
                 pitch_gravity_feedforward_nm: float = 0.0) -> None:
        self.pid = GimbalPid(yaw_pos, yaw_vel, pitch_pos, pitch_vel, pitch_gravity_feedforward_nm)
        self.yaw = {"pos": self.pid.yaw_pos, "vel": self.pid.yaw_vel, "plant": yaw_plant}
        self.pitch = {"pos": self.pid.pitch_pos, "vel": self.pid.pitch_vel, "plant": pitch_plant}

    # ``pitch_ff`` stays addressable on the wrapper because the tests tune it
    @property
    def pitch_ff(self) -> float:
        return self.pid.pitch_ff

    @pitch_ff.setter
    def pitch_ff(self, value: float) -> None:
        self.pid.pitch_ff = float(value)

    @classmethod
    def from_config(cls, robot_cfg: dict) -> "Gimbal":
        g, d = robot_cfg["gimbal"], robot_cfg["dynamics"]
        yaw_plant = GimbalAxisPlant(
            inertia_kg_m2=d["inertia_yaw_kg_m2"], friction_nm=d["friction_yaw_nm"],
            stiction_nm=d["stiction_yaw_nm"], torque_limit_nm=g["yaw"]["torque_limit_nm"],
            rate_limit_rad_s=g["yaw"]["rate_limit_rad_s"])
        pitch_plant = GimbalAxisPlant(
            inertia_kg_m2=d["inertia_pitch_kg_m2"], friction_nm=d["friction_pitch_nm"],
            stiction_nm=d["stiction_pitch_nm"], gravity_torque_nm=d["gravity_torque_pitch_nm"],
            torque_limit_nm=g["pitch"]["torque_limit_nm"],
            rate_limit_rad_s=g["pitch"]["rate_limit_rad_s"],
            angle_limit=tuple(g["pitch"]["travel_limit_rad"]))
        return cls(_gains(robot_cfg, "yaw", "angle_pid"), _gains(robot_cfg, "yaw", "velocity_pid"),
                   yaw_plant, _gains(robot_cfg, "pitch", "angle_pid"),
                   _gains(robot_cfg, "pitch", "velocity_pid"), pitch_plant,
                   float(d.get("gravity_torque_pitch_nm", 0.0)))

    def reset(self, yaw: float = 0.0, pitch: float = 0.0) -> None:
        self.yaw["plant"].reset(yaw)
        self.pitch["plant"].reset(pitch)
        self.pid.reset()

    def step(self, yaw_ref: float, pitch_ref: float, dt: float,
             yaw_rate_ff: float = 0.0, pitch_rate_ff: float = 0.0) -> dict:
        out = self.pid.step(yaw_ref, pitch_ref, self.yaw["plant"].angle, self.pitch["plant"].angle,
                            self.yaw["plant"].rate, self.pitch["plant"].rate, dt, yaw_rate_ff,
                            pitch_rate_ff)
        y_angle, y_rate = self.yaw["plant"].step(out["yaw_torque"], dt)
        p_angle, p_rate = self.pitch["plant"].step(out["pitch_torque"], dt)
        out.update({"yaw": y_angle, "pitch": p_angle, "yaw_rate": y_rate, "pitch_rate": p_rate})
        return out
