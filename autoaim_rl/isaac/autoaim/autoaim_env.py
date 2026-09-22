r"""Isaac Lab (DirectRLEnv) wrapper around the batched RM auto-aim task.

The auto-aim problem has no rigid bodies and no contacts: the target is a kinematic four-plate
ring, the projectile is a ballistic point mass and the "vision" is the detector -> PnP -> tracker
output (noisy, delayed, sometimes missing).  So the physics that matters lives in
``autoaim_vec.VecAutoAimCore`` (torch, GPU, ~350k env-steps/s at 4096 envs) and this class only
plugs it into Isaac Lab's DirectRLEnv contract:

* 1 control step == 1 core step == 10 ms (``decimation=1``, ``sim.dt=0.01``)
* obs 41 floats (see ``autoaim_vec`` module docstring), action 3 floats
  ``[yaw_rate_cmd, pitch_rate_cmd, fire]`` with the first two in [-1, 1]
* the scene is intentionally empty; PhysX still steps (irrelevant but free) which keeps this a
  normal Isaac Lab env for rsl_rl and leaves room for RTX-sensor/camera observations later.
"""

from __future__ import annotations

import sys
from pathlib import Path

import torch

from isaaclab.envs import DirectRLEnv, DirectRLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sim import SimulationCfg
from isaaclab.utils import configclass

THIS = Path(__file__).resolve().parent
if str(THIS) not in sys.path:
    sys.path.insert(0, str(THIS))

from autoaim_core import AutoAimConfig  # noqa: E402
from autoaim_vec import DrCfg, VecAutoAimCore  # noqa: E402
from autoaim_vecenv import base_aim_action  # noqa: E402


@configclass
class AutoAimEnvCfg(DirectRLEnvCfg):
    """100 Hz auto-aim task; one environment step is one 10 ms core step."""

    decimation: int = 1
    episode_length_s: float = 6.0
    action_space: int = 3
    observation_space: int = 50
    state_space: int = 0
    hits_to_kill: int = 0          # 0 = the episode only ends on the 6 s time limit
    spin_scale: float = 1.0        # curriculum: scales the sampled 2-14 rad/s spin range
    reward_scale: float = 0.05     # kept in O(1); see VecAutoAimCore.reward_scale
    dr_enabled: bool = True        # the measured real-robot domain randomisation
    obs_history: int = 1           # stack the last K observations (the policy's own filter)
    residual_aim: bool = False     # analytic fire control + policy correction (residual RL)
    sim: SimulationCfg = SimulationCfg(dt=1.0 / 100.0, render_interval=1)
    scene: InteractiveSceneCfg = InteractiveSceneCfg(
        num_envs=2048, env_spacing=1.0, replicate_physics=True
    )


class AutoAimEnv(DirectRLEnv):
    cfg: AutoAimEnvCfg

    def __init__(self, cfg: AutoAimEnvCfg, render_mode: str | None = None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        self.core = VecAutoAimCore(
            num_envs=self.num_envs,
            config=AutoAimConfig(),
            dr=DrCfg(enabled=bool(self.cfg.dr_enabled)),
            device=self.device,
            seed=int(self.cfg.seed or 0),
            episode_seconds=float(self.cfg.episode_length_s),
            hits_to_kill=int(self.cfg.hits_to_kill),
            reward_scale=float(self.cfg.reward_scale),
        )
        self.core.spin_scale = float(self.cfg.spin_scale)
        # DirectRLEnv reads reward/dones in separate hooks after _apply_action, so cache them.
        self._reward_buf = torch.zeros(self.num_envs, device=self.device)
        self._terminated = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self._truncated = torch.zeros_like(self._terminated)
        self.last_info: dict = {}
        self._hist_frames = [self.core.obs.clone() for _ in range(max(1, int(self.cfg.obs_history)))]
        self._last_reset = torch.zeros(0, dtype=torch.long, device=self.device)

    # -- DirectRLEnv contract -------------------------------------------------------------
    def _setup_scene(self) -> None:
        """Nothing to spawn: no articulation, no terrain, no contacts (see module docstring)."""

    def _pre_physics_step(self, actions: torch.Tensor) -> None:
        self.actions = actions.clone()

    def _apply_action(self) -> None:
        if self.cfg.residual_aim:
            # the analytic fire control supplies the base rate command; the policy adds a correction
            self.actions = self.actions.clone()
            self.actions[:, :2] = (self.actions[:, :2]
                                   + base_aim_action(self.core.obs, self.core)[:, :2])
        out = self.core.step(self.actions)
        self._reward_buf = out.reward
        self._terminated = out.terminated
        self._truncated = out.truncated
        self.last_info = out.info
        # keys must stay stable: the rsl_rl logger iterates the first step's dict.
        self.extras["log"] = {
            "hits_per_env": out.info["hits"].mean().detach(),
            "shots_per_env": out.info["shots"].mean().detach(),
            "misses_per_env": out.info["misses"].mean().detach(),
            "hit_rate": out.info["hit_rate_batch"].detach(),
            "aim_error_rad": out.info["aim_error_rad"].mean().detach(),
        }

    def _get_rewards(self) -> torch.Tensor:
        return self._reward_buf

    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        return self._terminated, self._truncated

    def _get_observations(self) -> dict:
        # MUST be a fresh tensor: rsl_rl's rollout storage keeps references, and core.obs is
        # updated in place every step, so handing out the live buffer silently replaced every
        # stored observation with the newest one -- the policy gradient was then computed against
        # states that never went with those actions (the Isaac run drifted from 1.5 deg to 43 deg
        # of aim error while the Isaac-free twin with the same settings stayed at ~30% hits).
        obs = self.core.obs.clone()
        if len(self._hist_frames) > 1:
            for i in range(len(self._hist_frames) - 1):
                self._hist_frames[i] = self._hist_frames[i + 1].clone()
            self._hist_frames[-1] = obs.clone()
            if int(self._last_reset.numel()) > 0:
                for frame in self._hist_frames:
                    frame[self._last_reset] = obs[self._last_reset]
        else:
            self._hist_frames[0] = obs.clone()
        stacked = (self._hist_frames[0] if len(self._hist_frames) == 1
                   else torch.cat(self._hist_frames, dim=-1))
        return {"policy": stacked}

    def _reset_idx(self, env_ids) -> None:
        super()._reset_idx(env_ids)
        self.core.reset(env_ids)
        self._last_reset = torch.as_tensor(env_ids, device=self.device, dtype=torch.long).flatten()

    # -- helpers used by the training/eval scripts ----------------------------------------
    def set_spin_scale(self, scale: float) -> None:
        """Curriculum knob: 0.5 = half spin speed, 1.0 = the production task."""

        self.core.spin_scale = float(scale)

    def describe(self) -> dict:
        return {
            "num_envs": self.num_envs,
            "device": str(self.device),
            "obs_dim": int(self.core.obs_dim),
            "action_dim": int(self.core.action_dim),
            "dt": float(self.core.dt),
            "max_episode_steps": int(self.core.max_episode_steps),
            "latency_steps": int(self.core.latency_steps),
            "spin_scale": float(self.core.spin_scale),
            "use_rotation_intercept": bool(self.core.use_rotation_intercept),
        }
