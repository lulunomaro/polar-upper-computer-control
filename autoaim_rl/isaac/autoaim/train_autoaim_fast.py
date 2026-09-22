r"""Isaac-free twin of ``train_autoaim_ppo.py``: identical PPO recipe, seconds per experiment.

Use this to tune the environment, the reward and the PPO knobs; use ``train_autoaim_ppo.py`` for
the production run inside Isaac Lab (and for anything that needs the camera viewport).  Both drive
the same ``VecAutoAimCore`` through rsl_rl, so a configuration that learns here learns there.

    .venv-isaaclab\Scripts\python.exe isaac\autoaim\train_autoaim_fast.py --num_envs 2048 \
        --max_iterations 300 --run_name fast_v1
    .venv-isaaclab\Scripts\python.exe isaac\autoaim\train_autoaim_fast.py --max_iterations 0 \
        --init_checkpoint <model.pt> --probe 600
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from datetime import datetime
from importlib import metadata
from pathlib import Path

import torch

THIS = Path(__file__).resolve().parent
REPO = THIS.parents[1]
sys.path.insert(0, str(THIS))

from isaaclab_rl.rsl_rl import (  # noqa: E402
    RslRlOnPolicyRunnerCfg, RslRlPpoActorCriticCfg, RslRlPpoAlgorithmCfg,
    handle_deprecated_rsl_rl_cfg)
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from autoaim_vec import DrCfg  # noqa: E402
from autoaim_vecenv import AutoAimVecEnv, obs_proportional  # noqa: E402


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="RM auto-aim PPO (fast, no Isaac)")
    p.add_argument("--num_envs", type=int, default=2048)
    p.add_argument("--max_iterations", type=int, default=300)
    p.add_argument("--steps_per_env", type=int, default=24)
    p.add_argument("--learning_rate", type=float, default=1.0e-4)
    p.add_argument("--init_std", type=float, default=0.05)
    p.add_argument("--entropy_coef", type=float, default=0.0005)
    p.add_argument("--normalize_adv", action="store_true",
                   help="standardise advantages per minibatch.  rsl_rl defaults this to False, and "
                        "with Adam that means a tiny-but-noisy advantage still produces a full-size "
                        "parameter step -- the prime suspect for 'fine-tuning always degrades'")
    p.add_argument("--schedule", default="fixed", choices=("fixed", "adaptive"),
                   help="adaptive = KL-driven learning-rate schedule (desired_kl)")
    p.add_argument("--hit_reward", type=float, default=None,
                   help="override AutoAimConfig.hit_reward (align the reward with 'more hits')")
    p.add_argument("--miss_penalty", type=float, default=None)
    p.add_argument("--aim_error_scale", type=float, default=None)
    p.add_argument("--episode_seconds", type=float, default=6.0)
    p.add_argument("--spin_scale", type=float, default=1.0)
    p.add_argument("--curriculum_iters", type=int, default=0)
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--device", type=str, default="cuda" if torch.cuda.is_available() else "cpu")
    p.add_argument("--run_name", type=str, default="fast")
    p.add_argument("--log_root", type=str, default=str(REPO / "logs" / "isaac_autoaim"))
    p.add_argument("--no_dr", action="store_true", help="disable the measured real-robot DR ranges")
    p.add_argument("--no_fire", action="store_true",
                   help="diagnostic: never fire, so only the aiming gradient is left")
    p.add_argument("--teacher_aim", action="store_true",
                   help="ablation: analytic aim law, the policy only learns WHEN to fire")
    p.add_argument("--residual_aim", action="store_true",
                   help="analytic aim law + policy *correction* (residual RL)")
    p.add_argument("--zero_rate_head", action="store_true",
                   help="with --residual_aim/--init_actor: zero the yaw/pitch output rows so the "
                        "residual starts at exactly 0 and the policy starts at the teacher's "
                        "operating point (keeping the learned trigger)")
    p.add_argument("--obs_history", type=int, default=1,
                   help="stack the last K observations so the policy can filter the 24-45 Hz, "
                        "40-120 ms-latent measurement chain itself")
    p.add_argument("--reward_scale", type=float, default=0.05,
                   help="multiply every reward; O(1) episode returns are what lets the critic fit")
    p.add_argument("--init_checkpoint", type=str, default="")
    p.add_argument("--init_actor", type=str, default="",
                   help="actor state dict from train_autoaim_bc.py (teacher warm start)")
    p.add_argument("--actor_std", type=float, default=None,
                   help="after a BC warm start, shrink the exploration std: with the teacher's "
                        "gain already in place, 0.15 of rate noise measures worse than a lower-gain "
                        "controller, so PPO happily trades the gain away (14.6%% -> 7.4%% hits)")
    p.add_argument("--fire_std", type=float, default=None,
                   help="exploration std for the *trigger* channel only.  A warm-started "
                        "trigger is conservative; with point-blank windows of ~50 ms and std 0.02 "
                        "PPO never explores 'fire much more', and the policy then engages only half "
                        "as often as the analytic baseline")
    p.add_argument("--freeze_actor_iters", type=int, default=0,
                   help="keep the (warm-started) actor frozen for this many iterations while the "
                        "critic catches up; a random critic's first advantages pushed the BC "
                        "policy from 14.8%% down to 5.8%% hits")
    p.add_argument("--save_interval", type=int, default=50)
    p.add_argument("--probe", type=int, default=0, help="deterministic evaluation steps after training")
    p.add_argument("--report", type=str, default="")
    return p.parse_args()


def runner_cfg(args) -> dict:
    cfg = RslRlOnPolicyRunnerCfg(
        seed=args.seed,
        device=args.device,
        num_steps_per_env=args.steps_per_env,
        max_iterations=args.max_iterations,
        obs_groups={"actor": ["policy"], "critic": ["policy"]},
        save_interval=args.save_interval,
        experiment_name="isaac_autoaim",
        run_name=args.run_name,
        clip_actions=1.0,
        check_for_nan=True,
        policy=RslRlPpoActorCriticCfg(
            init_noise_std=args.init_std, actor_hidden_dims=[256, 128, 64],
            critic_hidden_dims=[256, 128, 64], activation="elu"),
        algorithm=RslRlPpoAlgorithmCfg(
            value_loss_coef=1.0, use_clipped_value_loss=True, clip_param=0.2,
            entropy_coef=args.entropy_coef, num_learning_epochs=5, num_mini_batches=4,
            normalize_advantage_per_mini_batch=args.normalize_adv,
            learning_rate=args.learning_rate, schedule=args.schedule, gamma=0.99,
            lam=0.95, desired_kl=0.01, max_grad_norm=1.0),
    )
    return handle_deprecated_rsl_rl_cfg(cfg, metadata.version("rsl-rl-lib")).to_dict()


def spin_schedule(args) -> list:
    if args.curriculum_iters <= 0:
        return [(args.max_iterations, args.spin_scale)]
    chunks, done, out = 10, 0, []
    step = max(1, args.curriculum_iters // chunks)
    for i in range(chunks):
        n = step if i < chunks - 1 else max(1, args.curriculum_iters - done)
        done += n
        out.append((n, args.spin_scale + (1.0 - args.spin_scale) * (i + 1) / chunks))
    if args.max_iterations - done > 0:
        out.append((args.max_iterations - done, 1.0))
    return [(n, s) for n, s in out if n > 0]


def rollout(env: AutoAimVecEnv, action_fn, steps: int, label: str) -> dict:
    """Deterministic rollout with lifetime counters diffed around it."""

    env.reset()
    h0, s0, m0 = env.core.total_hits, env.core.total_shots, env.core.total_misses
    rew = 0.0
    err_sum = 0.0
    for _ in range(steps):
        a = action_fn(env)
        _, r, _, _ = env.step(a)
        rew += float(r.mean())
        err_sum += float(torch.rad2deg(env.core.aim_error_rad()).mean())
    hits, shots, misses = (env.core.total_hits - h0, env.core.total_shots - s0,
                           env.core.total_misses - m0)
    episodes = env.num_envs * steps / env.max_episode_length
    return {
        "label": label, "steps": steps, "hits": hits, "shots": shots, "misses": misses,
        "hit_rate": hits / max(shots, 1.0), "hits_per_env_episode": hits / max(episodes, 1e-9),
        "mean_reward_per_step": rew / max(steps, 1),
        "aim_error_deg_mean": err_sum / max(steps, 1),
    }




def main() -> None:
    args = parse_args()
    torch.manual_seed(args.seed)
    dr = DrCfg(enabled=not args.no_dr)
    import dataclasses
    from autoaim_core import AutoAimConfig
    overrides = {k: getattr(args, k) for k in ("hit_reward", "miss_penalty", "aim_error_scale")
                 if getattr(args, k) is not None}
    env_cfg = dataclasses.replace(AutoAimConfig(), **overrides) if overrides else AutoAimConfig()
    env = AutoAimVecEnv(num_envs=args.num_envs, device=args.device, dr=dr, seed=args.seed,
                        episode_seconds=args.episode_seconds, reward_scale=args.reward_scale,
                        force_no_fire=args.no_fire, teacher_aim=args.teacher_aim, config=env_cfg,
                        obs_history=args.obs_history, residual_aim=args.residual_aim)
    log_dir = os.path.join(
        args.log_root, datetime.now().strftime("%Y-%m-%d_%H-%M-%S") + "_" + args.run_name + "_fast"
    )
    os.makedirs(log_dir, exist_ok=True)
    runner = OnPolicyRunner(env, runner_cfg(args), log_dir=log_dir, device=args.device)
    if args.init_checkpoint:
        runner.load(args.init_checkpoint)
        print("[fast] warm start " + args.init_checkpoint, flush=True)
    if args.init_actor:
        ck = torch.load(args.init_actor, map_location=args.device, weights_only=False)
        sd = ck["actor"] if "actor" in ck else ck["actor_state_dict"]
        key = "mlp.0.weight"
        expect = env.num_actions * 0 + int(env.get_observations()["policy"].shape[-1])
        if key in sd and sd[key].shape[1] != expect:
            # zero-extend the warm start: the BC policy saw only the newest frame, which is the last
            # block of the stack, so the expanded actor starts out numerically identical to BC and
            # PPO is free to start using the older frames.
            w = sd[key]
            grown = torch.zeros(w.shape[0], expect, dtype=w.dtype, device=w.device)
            grown[:, expect - w.shape[1]:] = w
            sd[key] = grown
            print(f"[fast] expanded {key} {tuple(w.shape)} -> {tuple(grown.shape)}", flush=True)
        if args.zero_rate_head:
            out_w, out_b = "mlp.6.weight", "mlp.6.bias"
            if out_w in sd and out_b in sd:
                sd[out_w] = sd[out_w].clone()
                sd[out_b] = sd[out_b].clone()
                sd[out_w][:2, :] = 0.0
                sd[out_b][:2] = 0.0
                print("[fast] zeroed the yaw/pitch output rows (pure residual start)", flush=True)
        runner.alg.actor.load_state_dict(sd)
        print("[fast] actor warm start from " + args.init_actor, flush=True)
    if args.actor_std is not None:
        dist = runner.alg.actor.distribution
        std = float(args.actor_std)
        if hasattr(dist, "std_param"):
            dist.std_param.data.fill_(std)
        elif hasattr(dist, "log_std_param"):
            dist.log_std_param.data.fill_(torch.log(torch.tensor(std)))
        print(f"[fast] exploration std forced to {std}", flush=True)
    if args.fire_std is not None:
        dist = runner.alg.actor.distribution
        if hasattr(dist, "std_param"):
            dist.std_param.data[2] = float(args.fire_std)
        elif hasattr(dist, "log_std_param"):
            dist.log_std_param.data[2] = float(torch.log(torch.tensor(args.fire_std)))
        print(f"[fast] trigger exploration std forced to {args.fire_std}", flush=True)
    print(f"[fast] envs={env.num_envs} obs={env.core.obs_dim} dr={dr.enabled} log_dir={log_dir}",
          flush=True)
    t0 = time.perf_counter()
    trained = 0
    for n_iter, scale in spin_schedule(args):
        env.core.spin_scale = scale
        print(f"[fast] spin_scale={scale:.3f} for {n_iter} iterations", flush=True)
        remaining = n_iter
        if args.freeze_actor_iters > trained:
            head = min(remaining, args.freeze_actor_iters - trained)
            runner.alg.actor.requires_grad_(False)
            runner.learn(num_learning_iterations=head, init_at_random_ep_len=(trained == 0))
            trained += head
            remaining -= head
        if remaining > 0:
            runner.alg.actor.requires_grad_(True)
            runner.learn(num_learning_iterations=remaining, init_at_random_ep_len=(trained == 0))
            trained += remaining
    wall = time.perf_counter() - t0
    info = {"num_envs": env.num_envs, "obs_dim": env.core.obs_dim, "dr": dr.enabled,
            "iterations": args.max_iterations, "wall_s": wall, "log_dir": log_dir,
            "iters_per_s": args.max_iterations / max(wall, 1e-9)}
    if args.probe:
        # A fresh env inside inference_mode: the training rollout leaves the core's state tensors
        # as inference tensors, and a normal-mode reset on those is illegal in torch.
        with torch.inference_mode():
            penv = AutoAimVecEnv(num_envs=args.num_envs, device=args.device, dr=dr,
                                 seed=args.seed + 1, episode_seconds=args.episode_seconds,
                                 reward_scale=args.reward_scale, obs_history=args.obs_history,
                                 residual_aim=args.residual_aim)
            zeros = lambda e: torch.zeros(e.num_envs, e.num_actions, device=e.device)  # noqa: E731
            info["probe_idle"] = rollout(penv, zeros, args.probe, "idle")
            info["probe_obs_p"] = rollout(penv, lambda e: obs_proportional(e), args.probe, "obs-only-P")
            actor = runner.alg.actor      # MLPModel: forward without stochastic_output = the mean
            info["probe_policy"] = rollout(
                penv, lambda e: actor(e.get_observations().to(e.device)).clamp(-1, 1),
                args.probe, "policy-deterministic")
    print("[fast] " + json.dumps(info, indent=2, default=str), flush=True)
    if args.report:
        Path(args.report).write_text(json.dumps(info, indent=2, default=str), encoding="utf8")


if __name__ == "__main__":
    main()
