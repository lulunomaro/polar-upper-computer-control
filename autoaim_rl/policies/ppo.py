"""Recurrent PPO (project goal §17) with an asymmetric actor-critic.

Written here rather than pulled from a framework so it stays independent of Isaac Lab: the same
trainer drives the pure-Python chain (fast iteration, unit-testable) and can drive an Isaac Lab
adapter later.  The recurrence is handled the way a recurrent PPO has to be handled -- the rollout
stores the hidden state at every step, minibatches are taken over *environments* (so each
environment's sequence stays in order) and the stored hidden state is the starting point for the
replay.

The environment contract is deliberately tiny::

    env.num_envs, env.obs_dim, env.critic_obs_dim
    env.reset() -> None
    env.step(actions: Tensor[num_envs, 4]) -> (obs, critic_obs, reward, terminated, truncated, info)
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import torch

from .networks import NetworkCfg, RecurrentActorCritic


@dataclass
class PpoCfg:
    learning_rate: float = 1.0e-4
    gamma: float = 0.99
    gae_lambda: float = 0.95
    clip_range: float = 0.2
    entropy_coef: float = 0.001
    value_loss_coef: float = 2.0
    epochs: int = 5
    num_mini_batches: int = 4
    max_grad_norm: float = 1.0
    rollout_length: int = 24
    normalize_advantage: bool = True       # off: Adam amplifies noise advantages (measured)
    clip_value: bool = True
    target_kl: float | None = None
    # Behaviour-cloning pull on the trigger towards "fire whenever the gate allows".  Measured: the
    # trained trigger fires 6.8-7.3 of the 9.1-9.6 shots the environment's gate would allow at
    # 15-20 rad/s, and those skipped shots are *better* than the ones it takes (Z fires 9.4 shots at
    # 0.436 while the learned trigger fires 2.0 at 0.289 with the same aim).  An init prior alone does
    # not survive training (v23), so this keeps a small loss term on the head.
    fire_bc_weight: float = 0.0


class RolloutBuffer:
    """Time-major storage; ``hidden`` keeps the recurrent state that started each step."""

    def __init__(self, steps: int, num_envs: int, obs_dim: int, critic_obs_dim: int,
                 hidden_size: int, device) -> None:
        self.steps, self.num_envs = steps, num_envs
        self.obs = torch.zeros(steps, num_envs, obs_dim, device=device)
        self.critic_obs = torch.zeros(steps, num_envs, critic_obs_dim, device=device)
        self.actions = torch.zeros(steps, num_envs, 4, device=device)
        self.log_probs = torch.zeros(steps, num_envs, device=device)
        self.values = torch.zeros(steps, num_envs, device=device)
        self.rewards = torch.zeros(steps, num_envs, device=device)
        self.dones = torch.zeros(steps, num_envs, device=device)
        self.masks = torch.ones(steps, num_envs, device=device)
        self.hidden = torch.zeros(2, steps, num_envs, hidden_size, device=device)
        self.ptr = 0

    def add(self, obs, critic_obs, actions, log_probs, values, rewards, dones, masks, hidden) -> None:
        i = self.ptr
        self.obs[i] = obs
        self.critic_obs[i] = critic_obs
        self.actions[i] = actions
        self.log_probs[i] = log_probs
        self.values[i] = values
        self.rewards[i] = rewards
        self.dones[i] = dones
        self.masks[i] = masks
        self.hidden[0, i] = hidden[0][0]
        self.hidden[1, i] = hidden[1][0]
        self.ptr += 1

    def clear(self) -> None:
        self.ptr = 0

    def compute_gae(self, last_values: torch.Tensor, gamma: float, lam: float) -> torch.Tensor:
        advantages = torch.zeros_like(self.rewards)
        gae = torch.zeros(self.num_envs, device=self.rewards.device)
        for t in reversed(range(self.steps)):
            next_value = last_values if t == self.steps - 1 else self.values[t + 1]
            not_done = 1.0 - self.dones[t]
            delta = self.rewards[t] + gamma * next_value * not_done - self.values[t]
            gae = delta + gamma * lam * not_done * gae
            advantages[t] = gae
        return advantages


class RecurrentPPO:
    """Rollout collection, GAE and the clipped update for a recurrent actor-critic."""

    def __init__(self, policy: RecurrentActorCritic, cfg: PpoCfg | None = None,
                 device: str | torch.device = "cuda") -> None:
        self.cfg = cfg or PpoCfg()
        self.device = torch.device(device)
        self.policy = policy.to(self.device)
        self.optimizer = torch.optim.Adam(self.policy.parameters(), lr=self.cfg.learning_rate)
        self.history: list[dict] = []
        # Exponential moving average of the parameters, updated once per iteration.  The end-of-run
        # checkpoint is a single lucky (or unlucky) sample: the same recipe measured 26.19 vs 22.70
        # hits/episode on two seeds today.  An EMA over the last ~1/(1-decay) iterations is a cheap
        # variance reducer and is what gets evaluated when ``ema_decay`` is set.
        self.ema: dict[str, torch.Tensor] | None = None
        self.ema_decay: float | None = None

    def enable_ema(self, decay: float) -> None:
        if not 0.0 < decay < 1.0:
            raise ValueError("ema decay must be in (0, 1)")
        self.ema_decay = float(decay)
        self.ema = {k: v.detach().clone() for k, v in self.policy.state_dict().items()}

    def update_ema(self) -> None:
        if self.ema is None or self.ema_decay is None:
            return
        with torch.no_grad():
            for key, value in self.policy.state_dict().items():
                self.ema[key].mul_(self.ema_decay).add_(value.detach(), alpha=1.0 - self.ema_decay)

    def ema_state_dict(self) -> dict[str, torch.Tensor] | None:
        return None if self.ema is None else {k: v.detach().clone() for k, v in self.ema.items()}

    # -- rollout --------------------------------------------------------------------------
    def _masked_hidden(self, hidden, masks):
        keep = masks.reshape(1, -1, 1)
        return hidden[0] * keep, hidden[1] * keep

    def collect(self, env, hidden, obs, critic_obs):
        cfg = self.cfg
        buffer = RolloutBuffer(cfg.rollout_length, env.num_envs, env.obs_dim, env.critic_obs_dim,
                               self.policy.hidden_size, self.device)
        for _ in range(cfg.rollout_length):
            obs_t = torch.as_tensor(obs, device=self.device, dtype=torch.float32)
            cobs_t = torch.as_tensor(critic_obs, device=self.device, dtype=torch.float32)
            hidden_in = hidden
            with torch.no_grad():
                action, log_prob, value, hidden = self.policy.act(obs_t, cobs_t, hidden_in)
            next_obs, next_cobs, reward, terminated, truncated, info = env.step(
                action.cpu().numpy())
            done = torch.as_tensor(terminated | truncated, device=self.device, dtype=torch.float32)
            buffer.add(obs_t, cobs_t, action, log_prob, value,
                       torch.as_tensor(reward, device=self.device, dtype=torch.float32),
                       done, 1.0 - done, hidden_in)
            hidden = self._masked_hidden(hidden, 1.0 - done)
            obs, critic_obs = next_obs, next_cobs
        with torch.no_grad():
            _, _, last_values, _ = self.policy(
                torch.as_tensor(obs, device=self.device, dtype=torch.float32),
                torch.as_tensor(critic_obs, device=self.device, dtype=torch.float32), hidden)
        return buffer, last_values, hidden, obs, critic_obs

    # -- update ---------------------------------------------------------------------------
    def update(self, buffer: RolloutBuffer, last_values: torch.Tensor) -> dict:
        cfg = self.cfg
        advantages = buffer.compute_gae(last_values, cfg.gamma, cfg.gae_lambda)
        returns = advantages + buffer.values
        adv = advantages
        if cfg.normalize_advantage:
            adv = (adv - adv.mean()) / (adv.std() + 1e-8)
        n = buffer.num_envs
        mb = max(1, n // max(1, cfg.num_mini_batches))
        stats = {"policy_loss": 0.0, "value_loss": 0.0, "entropy": 0.0, "kl": 0.0, "updates": 0}
        for _ in range(cfg.epochs):
            perm = torch.randperm(n, device=self.device)
            for start in range(0, n, mb):
                idx = perm[start:start + mb]
                h = (buffer.hidden[0, 0][idx].unsqueeze(0).contiguous(),
                     buffer.hidden[1, 0][idx].unsqueeze(0).contiguous())
                means, logits, values = [], [], []
                for t in range(buffer.steps):
                    mean, fire_logit, value, h = self.policy(buffer.obs[t][idx],
                                                             buffer.critic_obs[t][idx], h)
                    means.append(mean)
                    logits.append(fire_logit)
                    values.append(value)
                dist = self.policy.distribution(torch.stack(means), torch.stack(logits))
                new_log_prob = dist.log_prob(buffer.actions[:, idx])
                entropy = dist.entropy().mean()
                value = torch.stack(values)
                old_log_prob = buffer.log_probs[:, idx]
                ratio = (new_log_prob - old_log_prob).exp()
                a = adv[:, idx]
                policy_loss = -torch.min(ratio * a,
                                         ratio.clamp(1 - cfg.clip_range, 1 + cfg.clip_range) * a
                                         ).mean()
                target = returns[:, idx]
                if cfg.clip_value:
                    v_clipped = buffer.values[:, idx] + (value - buffer.values[:, idx]).clamp(
                        -cfg.clip_range, cfg.clip_range)
                    value_loss = torch.max((value - target) ** 2, (v_clipped - target) ** 2).mean()
                else:
                    value_loss = ((value - target) ** 2).mean()
                loss = (policy_loss + cfg.value_loss_coef * value_loss
                        - cfg.entropy_coef * entropy)
                if cfg.fire_bc_weight > 0.0:
                    fire_target = torch.ones_like(torch.stack(logits))
                    bc = torch.nn.functional.binary_cross_entropy_with_logits(
                        torch.stack(logits), fire_target)
                    loss = loss + cfg.fire_bc_weight * bc
                self.optimizer.zero_grad(set_to_none=True)
                loss.backward()
                torch.nn.utils.clip_grad_norm_(self.policy.parameters(), cfg.max_grad_norm)
                self.optimizer.step()
                with torch.no_grad():
                    kl = (old_log_prob - new_log_prob).mean().item()
                # detach: these are bookkeeping numbers, and touching them as graph tensors both
                # warns and keeps the whole graph alive for no reason
                stats["policy_loss"] += float(policy_loss.detach())
                stats["value_loss"] += float(value_loss.detach())
                stats["entropy"] += float(entropy.detach())
                stats["kl"] += kl
                stats["updates"] += 1
        for key in ("policy_loss", "value_loss", "entropy", "kl"):
            stats[key] /= max(1, stats["updates"])
        return stats

    # -- loops ----------------------------------------------------------------------------
    def train(self, env, iterations: int, log_every: int = 1,
              reset_env: bool = True) -> list[dict]:
        """Run ``iterations`` PPO iterations.

        ``reset_env=False`` continues from the previous call's environment state.  Chunked logging
        (``train(env, 1)`` in a loop) *must* pass it, otherwise every chunk resets the environment
        and episodes never reach their horizon -- measured: the training hit rate stayed at ~1% for
        seven chunks because each chunk reset 256 environments every 12 s.
        """

        stream = None if reset_env else getattr(self, "_stream", None)
        if stream is None:
            obs, critic_obs = env.reset()
            hidden = self.policy.initial_hidden(env.num_envs, self.device)
        else:
            obs, critic_obs, hidden = stream
        new_stats: list[dict] = []
        for it in range(1, iterations + 1):
            buffer, last_values, hidden, obs, critic_obs = self.collect(env, hidden, obs, critic_obs)
            stats = self.update(buffer, last_values)
            stats["iteration"] = it
            stats["mean_reward"] = float(buffer.rewards.mean())
            self.history.append(stats)
            new_stats.append(stats)
            self.update_ema()
        self._stream = (obs, critic_obs, hidden)
        # only the entries this call produced: returning the whole history made the chunked
        # training script append it again on every chunk (list grew quadratically and the logged
        # iteration number exploded to 496 after a dozen chunks)
        return new_stats

    def evaluate(self, env, steps: int = 200) -> dict:
        obs, critic_obs = env.reset()
        hidden = self.policy.initial_hidden(env.num_envs, self.device)
        totals = None
        for _ in range(steps):
            obs_t = torch.as_tensor(obs, device=self.device, dtype=torch.float32)
            cobs_t = torch.as_tensor(critic_obs, device=self.device, dtype=torch.float32)
            with torch.no_grad():
                action, _, _, hidden = self.policy.act(obs_t, cobs_t, hidden, deterministic=True)
            obs, critic_obs, reward, terminated, truncated, info = env.step(action.cpu().numpy())
            done = torch.as_tensor(terminated | truncated, device=self.device, dtype=torch.float32)
            hidden = self._masked_hidden(hidden, 1.0 - done)
            totals = info
        return totals or {}

    # -- persistence ----------------------------------------------------------------------
    def save(self, path: str | Path, network_cfg: NetworkCfg | None = None,
             task: dict | None = None) -> None:
        state = self.ema_state_dict() or self.policy.state_dict()
        payload = {"policy": state, "cfg": self.cfg.__dict__,
                   "network": (network_cfg or self.policy.cfg).__dict__}
        if task is not None:
            # goal 0.15: the file has to say which task it is, or an evaluation can silently score a
            # different one -- see common/task_identity.py for the incident that motivated this
            payload["task"] = task
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        torch.save(payload, str(path))

    def load(self, path: str | Path) -> None:
        payload = torch.load(str(path), map_location=self.device, weights_only=False)
        self.policy.load_state_dict(payload["policy"])
