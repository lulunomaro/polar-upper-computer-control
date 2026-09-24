"""Gimbal articulation helpers for Isaac Lab (project goal §6, TASK 10).

The asset itself is ``assets/gimbal.xml`` (MJCF).  We convert it to USD with Isaac Lab's own MJCF
converter rather than hand-authoring USD, and the actuators are configured with **zero stiffness
and zero damping** so the only thing that moves the joints is ``set_joint_effort_target`` -- i.e.
the torque our PID computes, which is what goal §6 demands (no ideal position actuators).
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

import torch

THIS = Path(__file__).resolve()
ROOT = THIS.parents[2]                                  # .../autoaim_rl
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.config import load_config                   # noqa: E402


def ensure_gimbal_usd(force: bool = False) -> str:
    """Convert the MJCF once and return the USD path (cached under ``assets/generated``)."""

    from isaaclab.sim.converters import MjcfConverter, MjcfConverterCfg

    mjcf = ROOT / "gimbal_lab" / "assets" / "gimbal.xml"
    if not mjcf.exists():
        raise FileNotFoundError(mjcf)
    usd_dir = ROOT / "gimbal_lab" / "assets" / "generated"
    usd = usd_dir / "gimbal.usd"
    # ``fix_base`` is the importer's option for welding the root body to the world.  Without it the
    # MJCF is imported as a *floating* robot and a joint torque spins the base instead of the link
    # (measured: 5 N·m moved the yaw joint by 1e-34 rad because is_fixed_base was False).
    settings = {"fix_base": True, "self_collision": False, "collision_from_visuals": False}
    marker = usd_dir / "gimbal.usd.settings.json"
    import json

    cached_ok = (usd.exists() and marker.exists()
                 and json.loads(marker.read_text(encoding="utf8")) == settings)
    if cached_ok and not force:
        _dedupe_articulation_root(str(usd))          # idempotent: also cleans a cached asset
        return str(usd)
    usd_dir.mkdir(parents=True, exist_ok=True)
    converter = MjcfConverter(MjcfConverterCfg(asset_path=str(mjcf), usd_dir=str(usd_dir),
                                              force_usd_conversion=True,
                                              make_instanceable=False,
                                              fix_base=settings["fix_base"],
                                              self_collision=settings["self_collision"],
                                              collision_from_visuals=settings[
                                                  "collision_from_visuals"]))
    marker.write_text(json.dumps(settings), encoding="utf8")
    _dedupe_articulation_root(converter.usd_path)
    return converter.usd_path


def _dedupe_articulation_root(usd_path: str) -> None:
    """Keep exactly one ``ArticulationRootAPI`` (Isaac Lab refuses a USD with two).

    Isaac Sim's MJCF importer puts the API on both the wrapper Xform and the first rigid body, so
    spawning fails with "Expected exactly one ArticulationRootAPI prim ... found 2".  The body is
    the one that must keep it.
    """

    from pxr import Usd, UsdPhysics

    stage = Usd.Stage.Open(usd_path)
    holders = [prim for prim in stage.Traverse() if prim.HasAPI(UsdPhysics.ArticulationRootAPI)]
    if len(holders) <= 1:
        return
    # the body that parents the joints is the deepest prim; the wrapper Xform is above it
    keep = max(holders, key=lambda prim: prim.GetPath().pathElementCount)
    for prim in holders:
        if prim.GetPath() != keep.GetPath():
            prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
    stage.Save()


def gimbal_articulation_cfg(usd_path: str, prim_path: str = "/World/Gimbal",
                            use_actuators: bool = False):
    """ArticulationCfg for direct torque control.

    ``use_actuators=False`` is the important default: Isaac Lab then writes our effort target
    straight into PhysX ``set_dof_actuation_forces`` instead of routing it through a PD drive.
    With an ``ImplicitActuatorCfg`` (stiffness/damping zero) the effort target is *ignored* -- the
    joint does not move at all, which is exactly the failure this comment exists to prevent
    (measured: 0.5 N·m on the yaw joint for 200 ms moved it by 1e-34 rad).
    The torque limit is enforced by our own PID, like the firmware does before the CAN frame.
    """

    from isaaclab.assets import ArticulationCfg
    from isaaclab.sim import ArticulationRootPropertiesCfg, RigidBodyPropertiesCfg, UsdFileCfg

    robot = load_config("robot")["gimbal"]
    actuators = {}
    if use_actuators:
        from isaaclab.actuators import ImplicitActuatorCfg

        actuators = {
            "yaw_drive": ImplicitActuatorCfg(
                joint_names_expr=["yaw"], stiffness=0.0, damping=0.0,
                effort_limit_sim=float(robot["yaw"]["torque_limit_nm"]),
                velocity_limit_sim=float(robot["yaw"]["rate_limit_rad_s"])),
            "pitch_drive": ImplicitActuatorCfg(
                joint_names_expr=["pitch"], stiffness=0.0, damping=0.0,
                effort_limit_sim=float(robot["pitch"]["torque_limit_nm"]),
                velocity_limit_sim=float(robot["pitch"]["rate_limit_rad_s"])),
        }
    return ArticulationCfg(
        prim_path=prim_path,
        spawn=UsdFileCfg(
            usd_path=usd_path,
            rigid_props=RigidBodyPropertiesCfg(disable_gravity=False,
                                               max_depenetration_velocity=0.1),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, 0.0),
            joint_pos={"yaw": 0.0, "pitch": 0.0},
            joint_vel={".*": 0.0}),
        actuators=actuators,
    )


class ChainTargetRing:
    """Kinematic 4-armour ring: the plates rotate with the body (goal §9)."""

    def __init__(self, distance_m: float = 5.0, height_m: float = 0.35,
                 ring_radius_m: float = 0.3205, spin_rad_s: float = 6.0,
                 velocity_mps: tuple[float, float, float] = (0.0, 0.0, 0.0),
                 spin_accel_rad_s2: float = 0.0,
                 spin_sine_amp_rad_s: float = 0.0, spin_sine_hz: float = 0.0,
                 two_plate: bool = False) -> None:
        self.distance = float(distance_m)
        self.height = float(height_m)
        self.radius = float(ring_radius_m)
        self.spin = float(spin_rad_s)
        # goal 9/22: the ring can also translate and ramp its spin, so the sim2sim table can carry
        # the "Translation", "Spin + move" and "Spin reversal" rows the goal asks for.
        self.velocity = np.asarray(velocity_mps, dtype=float).reshape(3)
        self.spin_accel = float(spin_accel_rad_s2)
        # goal 9 "variable spin": omega(t) = spin + amp * sin(2*pi*f*t), integrated in closed form.
        # The rate is *not* clipped, so a large amplitude really reverses the ring through zero --
        # the same convention as the twin (gimbal_lab/envs/chain_vec_env.py).  Default 0 keeps every
        # earlier scenario bit-identical.
        self.spin_sine_amp = float(spin_sine_amp_rad_s)
        self.spin_sine_hz = float(spin_sine_hz)
        # goal 9 "2 / 4 plates": a robot may carry only the two opposite plates.  The twin parks the
        # missing pair far below the floor so they are neither visible to the sensor nor hittable, and
        # this uses the same convention so the two engines describe the same target.
        self.two_plate = bool(two_plate)
        self.time_offset = float(spin_rad_s) ** 2 / (2.0 * abs(spin_accel_rad_s2)) \
            if spin_accel_rad_s2 != 0.0 else 0.0

    def rate(self, t: float) -> float:
        """Instantaneous ring rate at time ``t`` (rad/s), before any direction sign is applied."""
        omega = self.spin + self.spin_accel * t if self.spin_accel != 0.0 else self.spin
        if self.spin_sine_amp != 0.0 and self.spin_sine_hz > 0.0:
            omega += self.spin_sine_amp * math.sin(2.0 * math.pi * self.spin_sine_hz * t)
        return omega

    def phase(self, t: float) -> float:
        phase = (self.spin * t + 0.5 * self.spin_accel * t * t if self.spin_accel != 0.0
                 else self.spin * t)
        if self.spin_sine_amp != 0.0 and self.spin_sine_hz > 0.0:
            # int_0^t amp*sin(2*pi*f*s) ds with the offset chosen so phase(0) == 0
            w = 2.0 * math.pi * self.spin_sine_hz
            phase += (self.spin_sine_amp / w) * (1.0 - math.cos(w * t))
        return phase

    def state(self, t: float) -> tuple[np.ndarray, np.ndarray]:
        centre = np.array([self.distance, 0.0, self.height]) + self.velocity * t
        phase = self.phase(t)
        angles = np.array([0.0, 0.5 * math.pi, math.pi, 1.5 * math.pi]) + phase
        normals = np.stack([np.cos(angles), np.sin(angles), np.zeros_like(angles)], axis=-1)
        plates = centre + self.radius * normals
        if self.two_plate:
            plates = plates.copy()
            plates[1] = -100.0          # the twin's parked convention
            plates[3] = -100.0
        return plates, normals


def apply_joint_torques(robot, torques, joint_ids: list[int] | None = None,
                        joint_velocities=None, friction_nm=None, damping_nm_s=None) -> None:
    """Push joint torques into PhysX **directly**, in this Isaac Lab version's supported form.

    Why not the high-level API: with ``actuators={}`` the class writes its own staging buffer
    (``_joint_effort_target_sim``), which nothing fills when there are no actuator models, so
    ``set_joint_effort_target`` + ``write_data_to_sim`` leaves the joints at zero torque --
    measured: 5 N·m produced 0 rad of motion.  And the raw view expects a **warp** array here
    (a torch tensor raises ``issubclass() arg 1 must be a class``), so the tensor is wrapped.

    ``torques`` is ``(num_envs, len(joint_ids))`` (or ``(num_envs, num_joints)`` when
    ``joint_ids`` is None).

    ``friction_nm`` / ``damping_nm_s`` are applied here rather than baked into the MJCF because
    MuJoCo's ``frictionloss`` arrives in PhysX ~15x too large (measured: 0.012 N·m became
    ~0.18 N·m).  The friction term is ``mu * tanh(w / 0.05)``, the same form the analytic plant
    in ``control/pid.py`` uses -- and it matters for *stability*: at low speed that term is worth
    ~0.24 N·m per rad/s of damping, without which the firmware-tuned PID limit-cycles
    (measured: 0.77 deg yaw / 1.34 deg pitch error on a constant reference).
    """

    import warp as wp

    if joint_ids is None:
        full = torques
    else:
        full = torch.zeros((torques.shape[0], robot.num_joints), device=torques.device,
                           dtype=torques.dtype)
        full[:, joint_ids] = torques
    if joint_velocities is not None and (friction_nm is not None or damping_nm_s is not None):
        vel = joint_velocities
        if joint_ids is not None and vel.shape[-1] != robot.num_joints:
            full_vel = torch.zeros_like(full)
            full_vel[:, joint_ids] = vel
            vel = full_vel
        if friction_nm is not None:
            mu = torch.as_tensor(friction_nm, device=full.device, dtype=full.dtype)
            full = full - mu * torch.tanh(vel / 0.05)
        if damping_nm_s is not None:
            b = torch.as_tensor(damping_nm_s, device=full.device, dtype=full.dtype)
            full = full - b * vel
    robot.root_physx_view.set_dof_actuation_forces(
        wp.from_torch(full.contiguous(), dtype=wp.float32), getattr(robot, "_ALL_INDICES"))
