"""Analytic exogenous sporting-test trajectories, with a strict integer-ns API.

This is evaluator/plant code, never source-actor input. Radians, seconds, metres.
Each physical plate has a permanent index; a high plate never turns into a low
plate. Observed-height changes arise from plate changes and/or whole-body lift.
"""
from __future__ import annotations
from dataclasses import asdict, dataclass, replace
import math

STEP_NS = 500_000
TARGET_ID = "blue_infantry"
PLATE_LABELS = ("front", "left", "back", "right")
PLATE_RADII_M = (.31, .26, .31, .26)
PLATE_YAWS_RAD = (0., math.pi / 2, math.pi, -math.pi / 2)
MECHANISMS = ("constant", "sine_nonreversing", "sine_reversing", "alternating_plate_heights", "whole_target_vertical_sine", "combined")

@dataclass(frozen=True)
class MotionSpec:
    mechanism: str
    theta0_rad: float
    rotation_phase_rad: float
    height_phase_rad: float
    omega_mean_rad_s: float = 2 * math.pi
    omega_amplitude_rad_s: float = 0.
    rotation_frequency_hz: float = .35
    plate_height_offsets_m: tuple[float,float,float,float] = (0.,0.,0.,0.)
    height_amplitude_m: float = 0.
    height_frequency_hz: float = .4
    distance_m: float = 3.5
    center_y_m: float = -1.8
    center_z_m: float = .25
    plate_local_z_m: float = .1
    plate_pitch_rad: float = -math.pi / 12

    def __post_init__(self):
        if self.mechanism not in MECHANISMS:
            raise ValueError("Unregistered mechanism")
        for key, value in asdict(self).items():
            if key in ("mechanism", "plate_height_offsets_m"):
                continue
            if isinstance(value, bool) or not math.isfinite(value):
                raise ValueError("Finite numeric motion values required: " + key)
        if len(self.plate_height_offsets_m) != 4 or not all(math.isfinite(v) for v in self.plate_height_offsets_m):
            raise ValueError("Four finite permanent height offsets required")
        if self.rotation_frequency_hz < 0 or self.height_frequency_hz < 0:
            raise ValueError("Frequencies cannot be negative")
        if self.omega_amplitude_rad_s and not self.rotation_frequency_hz:
            raise ValueError("Nonzero angular sinusoid requires positive frequency")
        if self.height_amplitude_m and not self.height_frequency_hz:
            raise ValueError("Nonzero vertical sinusoid requires positive frequency")
        if self.omega_amplitude_rad_s < 0 or self.height_amplitude_m < 0:
            raise ValueError("Amplitudes cannot be negative")


def motion_spec(case: dict) -> MotionSpec:
    """Consume the exact frozen trajectory values; do not rederive/randomize."""
    if case["motion"] != "analytic_dynamic_v1":
        raise ValueError("Only newly registered analytic_dynamic_v1 cases are accepted")
    trajectory = case["trajectory"]
    if trajectory["clock_unit"] != "integer_nanoseconds" or trajectory["time_origin_ns"] != 0:
        raise ValueError("Expected integer-ns trajectory with origin zero")
    if trajectory["rotation_phase_rad"] != case["dynamic_phase_rad"]:
        raise ValueError("Conflicting rotation phase fields")
    return MotionSpec(mechanism=case["mechanism"],
        theta0_rad=float(case["initial_target_yaw_rad"]),
        rotation_phase_rad=float(trajectory["rotation_phase_rad"]),
        height_phase_rad=float(trajectory["vertical_phase_rad"]),
        omega_mean_rad_s=float(trajectory["rotation_rate_bias_rad_s"]),
        omega_amplitude_rad_s=float(trajectory["rotation_rate_amplitude_rad_s"]),
        rotation_frequency_hz=float(trajectory["rotation_frequency_hz"]),
        plate_height_offsets_m=tuple(trajectory["plate_height_offsets_m"]),
        height_amplitude_m=float(trajectory["vertical_amplitude_m"]),
        height_frequency_hz=float(trajectory["vertical_frequency_hz"]),
        distance_m=float(case["distance_m"]))


def sample_at_ns(spec: MotionSpec, time_ns: int) -> dict:
    """Absolute-time closed form, avoiding accumulated theta or float clocks.

Negative times are allowed for derivative/continuity qualification. Simulations
start at zero. Keeping theta unwrapped preserves continuity through 2pi; sin/cos
naturally identify equivalent orientations. Height has zero mean, so its initial
value is A*sin(phi_height), not silently forced to the nominal center height.
"""
    if type(time_ns) is not int:
        raise TypeError("time_ns must be an exact Python int, not float/bool")
    t = time_ns / 1_000_000_000
    k = 2*math.pi*spec.rotation_frequency_hz
    h = 2*math.pi*spec.height_frequency_hz
    u = k*t + spec.rotation_phase_rad
    v = h*t + spec.height_phase_rad
    oscillatory_angle = (spec.omega_amplitude_rad_s/k*(
        math.cos(spec.rotation_phase_rad)-math.cos(u)) if k else 0.)
    theta = spec.theta0_rad + spec.omega_mean_rad_s*t + oscillatory_angle
    omega = spec.omega_mean_rad_s + spec.omega_amplitude_rad_s*math.sin(u)
    alpha = spec.omega_amplitude_rad_s*k*math.cos(u)
    z = spec.height_amplitude_m*math.sin(v)
    vz = spec.height_amplitude_m*h*math.cos(v)
    az = -spec.height_amplitude_m*h*h*math.sin(v)
    return dict(time_ns=time_ns, theta_rad=theta, omega_rad_s=omega,
                alpha_rad_s2=alpha, center_lift_m=z, center_vz_m_s=vz,
                center_az_m_s2=az)


def plate_states(spec: MotionSpec, time_ns: int) -> list[dict]:
    """Analytic collider/visual-body center, orientation and spatial velocity."""
    import numpy as np
    s = sample_at_ns(spec, time_ns)
    theta, omega = s["theta_rad"], s["omega_rad_s"]
    c, q = math.cos(theta), math.sin(theta)
    rz = np.array(((c,-q,0.),(q,c,0.),(0.,0.,1.)))
    pitch = spec.plate_pitch_rad
    cp, sp = math.cos(pitch), math.sin(pitch)
    ry = np.array(((cp,0.,sp),(0.,1.,0.),(-sp,0.,cp)))
    center = np.array((spec.distance_m,spec.center_y_m,spec.center_z_m+s["center_lift_m"]))
    states = []
    for index, (label, radius, beta) in enumerate(zip(PLATE_LABELS,PLATE_RADII_M,PLATE_YAWS_RAD)):
        local_z = spec.plate_local_z_m + spec.plate_height_offsets_m[index]
        rel = rz@np.array((radius*math.cos(beta),radius*math.sin(beta),local_z))
        velocity = np.cross((0.,0.,omega),rel) + (0.,0.,s["center_vz_m_s"])
        cb, sb = math.cos(beta), math.sin(beta)
        rbeta = np.array(((cb,-sb,0.),(sb,cb,0.),(0.,0.,1.)))
        states.append(dict(index=index,label=label,center_world_m=center+rel,
                           rotation_world_from_local=rz@rbeta@ry,
                           center_velocity_world_m_s=velocity,
                           angular_velocity_world_rad_s=np.array((0.,0.,omega)),
                           permanent_height_offset_m=local_z-spec.plate_local_z_m))
    return states
