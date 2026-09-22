r"""Minimal rsl_rl ``VecEnv`` around the torch auto-aim core -- no Isaac, no app launch.

The Isaac Lab wrapper (``autoaim_env.py``) is the production path, but every RL-config experiment
through it costs a 40 s Kit startup plus ~14 ms per control step.  This module gives the *same*
environment semantics (same core, same auto-reset, same extras) as a plain VecEnv, so reward and
policy debugging runs in seconds:

    env = AutoAimVecEnv(num_envs=2048, device="cuda")
    runner = OnPolicyRunner(env, cfg_dict, log_dir=None, device="cuda")
    runner.learn(100)
"""

from __future__ import annotations

import sys
from pathlib import Path

import torch
from tensordict import TensorDict

THIS = Path(__file__).resolve().parent
if str(THIS) not in sys.path:
    sys.path.insert(0, str(THIS))

from autoaim_vec import DrCfg, VecAutoAimCore  # noqa: E402
from autoaim_core import AutoAimConfig  # noqa: E402
from rsl_rl.env import VecEnv  # noqa: E402


def base_aim_action(newest: torch.Tensor, core, k: float = 4.0, tol: float = 0.02,
                    tol_mode: str = "fixed", tol_frac: float = 0.8) -> torch.Tensor:
    """Analytic fire control (teacher) from a *single-frame* observation, shape ``(N, 50)``.

    ``newest`` must be the newest frame -- with frame stacking the observation is
    ``[oldest | ... | newest]``, and reading the features at a fixed offset silently used the
    oldest frame, which made the base law 150 ms stale and put training and the exported graph's
    folded base law out of sync.
    """

    dim = core.plate_feature_dim
    feats = newest[:, 7:7 + dim * core.n_armor].reshape(-1, core.n_armor, dim)
    vis = feats[..., 0] > 0.5
    lead_az, lead_el = feats[..., 8], feats[..., 9]
    cost = torch.where(vis, lead_az.abs() + lead_el.abs(), torch.full_like(lead_az, 1e6))
    best = cost.argmin(dim=-1)[:, None]
    az = lead_az.gather(1, best).squeeze(1)
    el = lead_el.gather(1, best).squeeze(1)
    none = vis.any(dim=-1) == 0
    az = torch.where(none, torch.zeros_like(az), az)
    el = torch.where(none, torch.zeros_like(el), el)
    if tol_mode == "range":
        ranges = feats[..., 3].gather(1, best).squeeze(1) * 10.0
        tol_eff = (tol_frac * torch.atan(torch.tensor(0.5 * 0.135, device=ranges.device) / ranges))
        tol_eff = tol_eff.clamp(max=tol)
    else:
        tol_eff = torch.full_like(az, tol)
    fire = (az.abs() < tol_eff) & (el.abs() < tol_eff)
    return torch.stack(((az * k).clamp(-1, 1), (el * k).clamp(-1, 1),
                        torch.where(fire, 1.0, -1.0)), dim=-1)


def obs_proportional(env: "AutoAimVecEnv", k: float = 4.0, tol: float = 0.02,
                     tol_mode: str = "fixed", tol_frac: float = 0.8) -> torch.Tensor:
    """Analytic fire control that sees *only* the observation (used as teacher and as a baseline).

    Picks the visible plate whose ballistic lead is closest to the bore, commands a proportional
    rate command towards it, and fires when the lead is inside ``tol``.
    """

    obs = env.get_observations()["policy"]
    newest = obs[:, -env.core.obs_dim:]
    act = base_aim_action(newest, env.core, k=k, tol=tol, tol_mode=tol_mode, tol_frac=tol_frac)
    tracking = obs[:, -env.core.obs_dim + 6] > 0.5
    act[:, 2] = torch.where(tracking, act[:, 2], -torch.ones_like(act[:, 2]))
    return act


class AutoAimVecEnv(VecEnv):
    """``VecAutoAimCore`` behind the rsl_rl VecEnv contract (auto-reset included)."""

    def __init__(self, num_envs: int = 4096, device: str = "cuda", dr: DrCfg | None = None,
                 seed: int = 0, episode_seconds: float = 6.0, obs_group: str = "policy",
                 reward_scale: float = 1.0, force_no_fire: bool = False,
                 teacher_aim: bool = False, config: AutoAimConfig | None = None,
                 obs_history: int = 1, residual_aim: bool = False) -> None:
        self.core = VecAutoAimCore(
            num_envs, config=config, device=device, dr=dr, seed=seed,
            episode_seconds=episode_seconds, reward_scale=reward_scale
        )
        self.num_envs = int(num_envs)
        self.num_actions = int(self.core.action_dim)
        self.max_episode_length = int(self.core.max_episode_steps)
        self.device = self.core.device
        self.episode_length_buf = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        self.cfg: dict = {}
        self._group = obs_group
        self.force_no_fire = bool(force_no_fire)   # diagnostic: aim-only gradient
        # diagnostic/ablation: keep the analytic aim law and let the policy learn only *when* to
        # fire.  It localises whether PPO breaks the aiming channels or the trigger.
        self.teacher_aim = bool(teacher_aim)
        # Residual RL: the analytic fire control supplies the base rate command and the policy only
        # learns the *correction*.  The policy then never has to re-learn "observation -> rate"
        # (which is where the BC/PPO pair kept losing a degree of aim error); a warm start that
        # outputs roughly the teacher's action becomes a residual of ~0 and PPO starts exactly at
        # the teacher's operating point.
        self.residual_aim = bool(residual_aim)
        # Frame stacking: the perception chain delivers 24-45 Hz measurements with 40-120 ms of
        # latency, and the policy is what has to filter them.  A memoryless MLP can only use the
        # single (stale, noisy) frame; stacking the last K observations gives it the history the
        # real tracker gets from its EKF.
        self.obs_history = max(1, int(obs_history))
        self._frames = [self.core.obs.clone() for _ in range(self.obs_history)]
        self._obs = self._wrap(self._stacked())

    def _stacked(self) -> torch.Tensor:
        return self._frames[0] if self.obs_history == 1 else torch.cat(self._frames, dim=-1)

    def _wrap(self, obs: torch.Tensor) -> TensorDict:
        return TensorDict({self._group: obs.clone()}, batch_size=[self.num_envs])

    def _push(self, obs: torch.Tensor, env_ids: torch.Tensor | None = None) -> None:
        """Append the newest observation; ``env_ids`` also *reset* the history for those envs."""

        if self.obs_history == 1:
            self._frames[0] = obs.clone()
            return
        for i in range(self.obs_history - 1):
            self._frames[i] = self._frames[i + 1].clone()
        self._frames[-1] = obs.clone()
        if env_ids is not None and int(env_ids.numel()) > 0:
            for f in self._frames:
                f[env_ids] = obs[env_ids]

    def get_observations(self) -> TensorDict:
        return self._obs

    def reset(self) -> TensorDict:
        self.core.reset()
        self.episode_length_buf.zero_()
        self._frames = [self.core.obs.clone() for _ in range(self.obs_history)]
        self._obs = self._wrap(self._stacked())
        return self._obs

    def step(self, actions: torch.Tensor):
        if self.residual_aim:
            actions = actions.clone()
            actions[:, :2] = actions[:, :2] + obs_proportional(self)[:, :2]
        if self.teacher_aim:
            actions = actions.clone()
            actions[:, :2] = obs_proportional(self)[:, :2]
        if self.force_no_fire:
            actions = actions.clone()
            actions[:, 2] = -1.0
        out = self.core.step(actions)
        # Snapshot everything BEFORE the auto-reset: out.terminated / out.truncated / info values
        # are live views on the core's own buffers, and core.reset() clears them.  Reading them
        # afterwards silently turned every time-out into a true termination, so rsl_rl never
        # bootstrapped at episode end and PPO had no usable value estimate (this is the bug that
        # made the fast harness diverge on a static target).
        reward = out.reward
        terminated = out.terminated.clone()
        truncated = out.truncated.clone()
        log = {
            "hits_per_env": out.info["hits"].mean().detach(),
            "shots_per_env": out.info["shots"].mean().detach(),
            "misses_per_env": out.info["misses"].mean().detach(),
            "hit_rate": out.info["hit_rate_batch"].detach(),
            "aim_error_rad": out.info["aim_error_rad"].mean().detach(),
            "tracking_frac": out.info["tracking_frac"].detach(),
        }
        obs = self.core.obs.clone()
        self.episode_length_buf = self.episode_length_buf + 1
        done = terminated | truncated
        reset_ids = None
        if bool(done.any()):
            reset_ids = done.nonzero(as_tuple=False).squeeze(-1)
            self.core.reset(reset_ids)
            self.episode_length_buf[done] = 0
            obs = self.core.obs.clone()
        self._push(obs, reset_ids)
        self._obs = self._wrap(self._stacked())
        return self._obs, reward, done, {"log": log, "time_outs": truncated}
