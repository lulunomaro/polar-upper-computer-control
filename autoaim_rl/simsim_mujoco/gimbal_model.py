"""MuJoCo gimbal for Sim2Sim (project goal §20).

The goal is explicit that MuJoCo must **not** copy Isaac Lab's implementation: it shares only the
observation spec, the action spec, the policy and the scenario definition.  So this file loads the
very same asset (``gimbal_lab/assets/gimbal.xml``) into a different engine and drives it with the
*same* control code (``control/pid.py``) -- the gap that comes out is therefore engine/model gap,
not "we wrote a second toy model".

MuJoCo handles joint friction and damping natively (unlike the MJCF->PhysX import, which scaled
``frictionloss`` by ~15x), so the configured values are written into the model here.
"""

from __future__ import annotations

from pathlib import Path
import sys

import mujoco
import numpy as np

THIS = Path(__file__).resolve()
ROOT = THIS.parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.config import load_config  # noqa: E402

ASSET = ROOT / "gimbal_lab" / "assets" / "gimbal.xml"


class MuJoCoGimbal:
    """Two-DOF gimbal: torque in, joint state out."""

    def __init__(self, asset: str | Path | None = None, physics_substeps: int = 10,
                 timestep: float = 1.0e-4) -> None:
        self.model = mujoco.MjModel.from_xml_path(str(asset or ASSET))
        self.model.opt.timestep = float(timestep)
        self.data = mujoco.MjData(self.model)
        robot = load_config("robot")
        dyn = robot["dynamics"]
        for name, friction, damping in (
                ("yaw", dyn["friction_yaw_nm"], dyn["viscous_damping_yaw_nm_s"]),
                ("pitch", dyn["friction_pitch_nm"], dyn["viscous_damping_pitch_nm_s"])):
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if jid < 0:
                raise ValueError(f"joint {name!r} missing from {asset or ASSET}")
            dof = self.model.jnt_dofadr[jid]
            self.model.dof_frictionloss[dof] = float(friction)
            self.model.dof_damping[dof] = float(damping)
        self.actuator = {
            name: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{name}_motor")
            for name in ("yaw", "pitch")}
        self.qpos_adr = {
            name: self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT,
                                                           name)]
            for name in ("yaw", "pitch")}
        self.dof_adr = {
            name: self.model.jnt_dofadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT,
                                                          name)]
            for name in ("yaw", "pitch")}
        self.physics_substeps = int(physics_substeps)
        self.reset()

    def reset(self, yaw: float = 0.0, pitch: float = 0.0) -> None:
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[self.qpos_adr["yaw"]] = float(yaw)
        self.data.qpos[self.qpos_adr["pitch"]] = float(pitch)
        self.data.ctrl[self.actuator["yaw"]] = 0.0
        self.data.ctrl[self.actuator["pitch"]] = 0.0
        mujoco.mj_forward(self.model, self.data)

    @property
    def state(self) -> dict:
        return {
            "yaw": float(self.data.qpos[self.qpos_adr["yaw"]]),
            "pitch": float(self.data.qpos[self.qpos_adr["pitch"]]),
            "yaw_rate": float(self.data.qvel[self.dof_adr["yaw"]]),
            "pitch_rate": float(self.data.qvel[self.dof_adr["pitch"]]),
        }

    def step(self, torque_yaw: float, torque_pitch: float, dt: float) -> dict:
        """Hold the torque for ``dt`` seconds (``physics_substeps`` MuJoCo steps)."""

        if not (np.isfinite(torque_yaw) and np.isfinite(torque_pitch)):
            raise ValueError("torque must be finite")
        self.data.ctrl[self.actuator["yaw"]] = float(torque_yaw)
        self.data.ctrl[self.actuator["pitch"]] = float(torque_pitch)
        inner = dt / max(1, self.physics_substeps)
        for _ in range(max(1, self.physics_substeps)):
            self.model.opt.timestep = inner
            mujoco.mj_step(self.model, self.data)
        return self.state
