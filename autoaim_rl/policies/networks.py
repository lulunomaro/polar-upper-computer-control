"""Recurrent actor with an asymmetric critic (project goal §4/§5).

    observation (21, real-robot only) -> MLP 256-256 -> GRU(128) -> shared latent
                                                                    |-> aim head  -> dx,dy,dz
                                                                    |-> fire head -> logit
    critic_observation (privileged)  -> MLP 256-256 -> GRU(128) -> value

The actor never sees the privileged group: it contains exactly what the robot can measure plus
the GRU's own memory of the past.  The critic may see the truth (true velocity, spin centre,
armour phase, sensor/fire delays, randomised motor parameters), which is what makes the value
function learnable without leaking anything into the deployed network -- and only the actor is
exported (goal §5, §25).
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import torch
import torch.nn as nn


@dataclass(frozen=True)
class NetworkCfg:
    obs_dim: int = 21
    critic_obs_dim: int = 21
    feature_mlp: tuple[int, ...] = (256, 256)
    critic_mlp: tuple[int, ...] = (256, 256)
    gru_hidden: int = 128
    head_hidden: tuple[int, ...] = (128,)
    action_dim: int = 3
    init_noise_std: float = 0.3
    min_noise_std: float = 0.02
    max_noise_std: float = 1.0
    init_fire_logit: float = 0.0      # >0 starts the trigger on the "fire when allowed" side

    def validate(self) -> None:
        for name in ("obs_dim", "critic_obs_dim", "gru_hidden", "action_dim"):
            if int(getattr(self, name)) <= 0:
                raise ValueError(f"{name} must be positive")
        if not 0.0 < self.min_noise_std <= self.init_noise_std <= self.max_noise_std:
            raise ValueError("noise std bounds are inconsistent")


def _mlp(sizes: tuple[int, ...], activation=nn.ELU) -> nn.Sequential:
    layers: list[nn.Module] = []
    for i in range(len(sizes) - 1):
        layers += [nn.Linear(sizes[i], sizes[i + 1]), activation()]
    return nn.Sequential(*layers)


class RecurrentActorCritic(nn.Module):
    def __init__(self, cfg: NetworkCfg, zero_init_aim: bool = True) -> None:
        super().__init__()
        cfg.validate()
        self.cfg = cfg
        self.actor_encoder = _mlp((cfg.obs_dim, *cfg.feature_mlp))
        self.critic_encoder = _mlp((cfg.critic_obs_dim, *cfg.critic_mlp))
        self.actor_gru = nn.GRU(cfg.feature_mlp[-1], cfg.gru_hidden)
        self.critic_gru = nn.GRU(cfg.critic_mlp[-1], cfg.gru_hidden)
        self.aim_head = _mlp((cfg.gru_hidden, *cfg.head_hidden, cfg.action_dim))
        self.fire_head = _mlp((cfg.gru_hidden, *cfg.head_hidden, 1))
        self.critic_head = nn.Linear(cfg.gru_hidden, 1)
        self.log_std = nn.Parameter(torch.full((cfg.action_dim,), math.log(cfg.init_noise_std)))
        # Prior on the trigger.  The environment already gates the shot (fresh measurement + the bore
        # within a few degrees of the commanded aim), so "fire whenever the gate is open" is a strong
        # baseline: measured on the v21 policy, that behaviour takes 4.3-4.7 hits per episode at
        # 15-20 rad/s where the learned (timid) trigger takes 0.4-0.8 -- the trigger, not the aim, is
        # the remaining loss at high spin.  A positive bias starts the head on the right side of zero
        # so PPO has to *argue* the policy out of firing rather than discover firing from scratch.
        if cfg.init_fire_logit != 0.0:
            nn.init.constant_(self.fire_head[-2].bias, float(cfg.init_fire_logit))
            nn.init.zeros_(self.fire_head[-2].weight)
        # the aim head starts at exactly zero, so a residual policy begins at the analytic baseline
        # instead of at a random offset (measured: a random head scored 0.12 where the baseline it
        # is supposed to improve on scored 0.37-0.87 in the same harness)
        self.zero_init_aim = bool(zero_init_aim)
        if self.zero_init_aim:
            nn.init.zeros_(self.aim_head[-2].weight)
            nn.init.zeros_(self.aim_head[-2].bias)
        # Optional mask on the aim head's output.  ``aim_mask`` scales the mean before the
        # distribution is built, so a zero mask is a *policy* that emits no correction while still
        # learning the trigger and the value function, and the head itself gets no gradient (the
        # chain rule multiplies by the mask).  Used by the aim warm-up: learn the trigger on top of
        # the analytic base first, then open the residual (measured: the un-warmed head settles on a
        # ~0.2-0.3 m offset that costs 0.3 hit rate on a stationary target).
        self.aim_mask: torch.Tensor | None = None
        # Optional override of the fire logit.  Same idea as the aim warm-up, for the trigger: measured
        # on v21/v25 the trained trigger fires 6.8-7.3 of the ~9.1-9.6 shots the gate would allow, and
        # every extra gated shot is worth ~+0.45*10 - 0.55*3 = +2.9 raw reward.  Freezing the logit for
        # the first part of a run lets the value function and the aim be learnt under "fire whenever
        # allowed" (baseline B's behaviour) before the head is allowed to argue for holding fire.
        self.fire_override: float | None = None

    # -- helpers ---------------------------------------------------------------------------
    @property
    def hidden_size(self) -> int:
        return self.cfg.gru_hidden

    def initial_hidden(self, num_envs: int, device=None) -> tuple[torch.Tensor, torch.Tensor]:
        device = device or self.log_std.device
        zeros = torch.zeros(1, num_envs, self.hidden_size, device=device)
        return zeros.clone(), zeros.clone()

    def _std(self) -> torch.Tensor:
        return self.log_std.clamp(math.log(self.cfg.min_noise_std),
                                  math.log(self.cfg.max_noise_std)).exp()

    def forward(self, obs: torch.Tensor, critic_obs: torch.Tensor,
                hidden: tuple[torch.Tensor, torch.Tensor] | None = None,
                masks: torch.Tensor | None = None):
        """One step.  ``masks`` is 1 for "keep the memory", 0 for "this env just reset"."""

        if obs.dim() == 1:
            obs = obs.unsqueeze(0)
        if critic_obs.dim() == 1:
            critic_obs = critic_obs.unsqueeze(0)
        a_h, c_h = hidden if hidden is not None else self.initial_hidden(obs.shape[0], obs.device)
        if masks is not None:
            keep = masks.reshape(1, -1, 1).to(a_h.dtype)
            a_h = a_h * keep
            c_h = c_h * keep
        a_seq = self.actor_encoder(obs).unsqueeze(0)
        c_seq = self.critic_encoder(critic_obs).unsqueeze(0)
        a_out, a_h = self.actor_gru(a_seq, a_h)
        c_out, c_h = self.critic_gru(c_seq, c_h)
        latent = a_out.squeeze(0)
        mean = self.aim_head(latent)
        if self.aim_mask is not None:
            mean = mean * self.aim_mask.to(mean.device)
        fire_logit = self.fire_head(latent).squeeze(-1)
        if self.fire_override is not None:
            fire_logit = torch.full_like(fire_logit, float(self.fire_override))
        value = self.critic_head(c_out.squeeze(0)).squeeze(-1)
        return mean, fire_logit, value, (a_h, c_h)

    def actor_forward(self, obs: torch.Tensor, actor_hidden: torch.Tensor):
        """Actor-only path: what the deployed ONNX contains (no critic anywhere in it, goal §5)."""

        if obs.dim() == 1:
            obs = obs.unsqueeze(0)
        out, new_hidden = self.actor_gru(self.actor_encoder(obs).unsqueeze(0), actor_hidden)
        latent = out.squeeze(0)
        return self.aim_head(latent), self.fire_head(latent).squeeze(-1), new_hidden

    def set_aim_mask(self, value: float | None) -> None:
        """``None`` = unmasked, 0.0 = the policy emits no hit-point correction at all."""

        if value is None:
            self.aim_mask = None
            return
        self.aim_mask = torch.full((self.cfg.action_dim,), float(value))

    def rezero_aim_head(self) -> None:
        """Re-apply the zero initialisation (used when an aim warm-up ends)."""

        nn.init.zeros_(self.aim_head[-2].weight)
        nn.init.zeros_(self.aim_head[-2].bias)

    def set_fire_override(self, value: float | None) -> None:
        """Pin the fire logit to a constant (``None`` = let the head decide again)."""

        self.fire_override = None if value is None else float(value)

    def distribution(self, mean: torch.Tensor, fire_logit: torch.Tensor,
                     std: torch.Tensor | None = None):
        """Action distribution.  ``std`` defaults to the learned (clamped) noise."""

        if std is None:
            std = self._std().expand_as(mean)
        return GaussianBernoulli(mean, std, fire_logit)

    def act(self, obs: torch.Tensor, critic_obs: torch.Tensor,
            hidden: tuple[torch.Tensor, torch.Tensor] | None = None,
            masks: torch.Tensor | None = None, deterministic: bool = False):
        mean, fire_logit, value, new_hidden = self(obs, critic_obs, hidden, masks)
        dist = self.distribution(mean, fire_logit)
        action = dist.mode() if deterministic else dist.sample()
        log_prob = dist.log_prob(action)
        return action, log_prob, value, new_hidden


class GaussianBernoulli:
    """Diagonal Gaussian for the hit-point correction + Bernoulli for the trigger."""

    def __init__(self, mean: torch.Tensor, std: torch.Tensor, fire_logit: torch.Tensor) -> None:
        self.mean, self.std, self.fire_logit = mean, std, fire_logit

    def sample(self) -> torch.Tensor:
        noise = torch.randn_like(self.mean) * self.std
        fire = (torch.rand_like(self.fire_logit) < torch.sigmoid(self.fire_logit)).float()
        return torch.cat((self.mean + noise, fire.unsqueeze(-1)), dim=-1)

    def mode(self) -> torch.Tensor:
        fire = (self.fire_logit > 0).float()
        return torch.cat((self.mean, fire.unsqueeze(-1)), dim=-1)

    def log_prob(self, action: torch.Tensor) -> torch.Tensor:
        aim, fire = action[..., :3], action[..., 3]
        var = (self.std ** 2).clamp_min(1e-8)
        gauss = -0.5 * (((aim - self.mean) ** 2) / var + torch.log(2 * math.pi * var))
        p = torch.sigmoid(self.fire_logit).clamp(1e-6, 1 - 1e-6)
        bern = fire * torch.log(p) + (1 - fire) * torch.log(1 - p)
        return gauss.sum(-1) + bern

    def entropy(self) -> torch.Tensor:
        gauss = 0.5 * torch.log(2 * math.pi * math.e * (self.std ** 2).clamp_min(1e-8))
        p = torch.sigmoid(self.fire_logit).clamp(1e-6, 1 - 1e-6)
        bern = -(p * torch.log(p) + (1 - p) * torch.log(1 - p))
        return gauss.sum(-1) + bern
