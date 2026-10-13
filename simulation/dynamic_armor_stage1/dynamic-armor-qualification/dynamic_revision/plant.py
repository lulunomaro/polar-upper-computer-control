"""Prescribed target motion synchronized with the preserved collision integrator.

All target DOFs are externally prescribed: base_x/base_y and both gimbal
angles/velocities are locked to zero; base_yaw/base_z follow analytic motion.
The own red_sentry DOFs and sporting projectile retain MuJoCo and preserved
judge dynamics. This is not a target chassis/drive/gimbal-servo model.
"""
from __future__ import annotations
import mujoco
from benchmark.plant import BenchSimulation
from .motion import STEP_NS, TARGET_ID, motion_spec, sample_at_ns


class DynamicBenchSimulation(BenchSimulation):
    def __init__(self,*args,case,**kwargs):
        self.motion_spec = motion_spec(case)
        self.physics_step = 0
        self._in_physics_step = False
        super().__init__(*args,**kwargs)
        if abs(self.model.opt.timestep - STEP_NS/1e9)>1e-15:
            raise ValueError("Dynamic fixture requires exact 500000ns physics steps")

    @property
    def time_ns(self):
        return self.physics_step * STEP_NS

    def reset(self):
        self.physics_step = 0
        self._in_physics_step = False
        super().reset()
        self._synchronize_target(0)

    def _synchronize_target(self,time_ns):
        state = sample_at_ns(self.motion_spec,time_ns)
        for name, position, velocity in (
                ("base_x",0.,0.),("base_y",0.,0.),
                ("base_yaw",state["theta_rad"],state["omega_rad_s"]),
                ("base_z",state["center_lift_m"],state["center_vz_m_s"]),
                ("gimbal_yaw",0.,0.),("gimbal_pitch",0.,0.)):
            joint = self.model.joint(TARGET_ID+"__"+name).id
            self.data.qpos[self.model.jnt_qposadr[joint]] = position
            self.data.qvel[self.model.jnt_dofadr[joint]] = velocity
        # MatchSimulation advances a float clock internally. Re-anchor it from
        # the exact event grid each tick before launch, rendering and collision.
        self.data.time = time_ns/1e9
        mujoco.mj_forward(self.model,self.data)

    def step(self,commands=None):
        if self.paused or self.judge.terminal:
            return
        self._synchronize_target(self.time_ns)
        self._in_physics_step = True
        try:
            super().step(commands)
        finally:
            self._in_physics_step = False
        self.physics_step += 1
        if abs(self.data.time-self.time_ns/1e9)>1e-15:
            raise AssertionError("Dynamic step clock diverged")

    def _advance_projectiles(self,before,rot0,dt):
        if not self._in_physics_step:
            raise RuntimeError("Collision must occur only inside the synchronized physics step")
        # 'before' and rot0 were captured by the original step at t0 after the
        # t0 synchronization. Replace the integrated target with exact t1 state
        # before ANY projectile collision, relative velocity or judge evaluation.
        self._synchronize_target((self.physics_step+1)*STEP_NS)
        super()._advance_projectiles(before,rot0,dt)

    def dynamic_snapshot(self,time_ns=None):
        """Evaluator-only actual state plus analytic residual; never actor input.

        This reads current geometry and refuses a mismatched requested timestamp
        rather than returning analytically fabricated "actual" values.
        """
        import numpy as np
        from .motion import plate_states, PLATE_LABELS
        if time_ns is None:
            time_ns = self.time_ns
        if type(time_ns) is not int or time_ns != self.time_ns:
            raise ValueError("Snapshot timestamp must match the actual physics state")
        expected = sample_at_ns(self.motion_spec,time_ns)
        root_joints = {}
        for name in ("base_x","base_y","base_yaw","base_z"):
            joint = self.model.joint(TARGET_ID+"__"+name).id
            root_joints[name] = dict(position=float(self.data.qpos[self.model.jnt_qposadr[joint]]),
                velocity=float(self.data.qvel[self.model.jnt_dofadr[joint]]))
        plates = []
        for p in plate_states(self.motion_spec,time_ns):
            geom = self.model.geom(TARGET_ID+"__armor_"+p["label"]).id
            body = self.model.body(TARGET_ID+"__visual_"+p["label"]).id
            jacp = np.zeros((3,self.model.nv)); jacr = np.zeros_like(jacp)
            mujoco.mj_jacGeom(self.model,self.data,jacp,jacr,geom)
            center = self.data.geom_xpos[geom].copy()
            rotation = self.data.geom_xmat[geom].reshape(3,3).copy()
            velocity = jacp@self.data.qvel; angular = jacr@self.data.qvel
            actual = dict(center_world_m=center.tolist(),rotation_world_from_local=rotation.tolist(),
                center_velocity_world_m_s=velocity.tolist(),angular_velocity_world_rad_s=angular.tolist(),
                visual_body_center_world_m=self.data.xpos[body].tolist())
            residual = dict(center_m=float(np.max(np.abs(center-p["center_world_m"]))),
                rotation=float(np.max(np.abs(rotation-p["rotation_world_from_local"]))),
                velocity_m_s=float(np.max(np.abs(velocity-p["center_velocity_world_m_s"]))),
                angular_velocity_rad_s=float(np.max(np.abs(angular-p["angular_velocity_world_rad_s"]))),
                visual_collider_center_m=float(np.max(np.abs(center-self.data.xpos[body]))))
            plates.append(dict(index=p["index"],label=p["label"],geom_name=TARGET_ID+"__armor_"+p["label"],
                actual=actual,expected={k:v.tolist() if hasattr(v,"tolist") else v for k,v in p.items()},
                max_abs_residual=residual))
        return dict(schema="rmcs-evaluator-dynamic-snapshot-v1",time_ns=time_ns,
            target_control="externally_prescribed_kinematic",actual_root_joints=root_joints,
            expected_root=expected,plates=plates)
