r"""Behaviour-cloning warm start for the auto-aim policy, distilled from the analytic fire control.

PPO from scratch on this task does not converge: it optimises the reward it is given (a negated
reward drives the aim error to its maximum, which proves the machinery works) but the useful
behaviour -- point at the fire-control lead point, then fire -- is a coordination the random
initial policy never stumbles on, while "stop firing and stop moving" is immediately rewarded.
The fix is the classic one used on the real robot as well: a scripted teacher already scores 13%
hits from the observation alone, so distill it into the actor with supervised regression and let
PPO refine from there.

    .venv-isaaclab\Scripts\python.exe isaac\autoaim\train_autoaim_bc.py --out logs/autoaim_bc.pt
    .venv-isaaclab\Scripts\python.exe isaac\autoaim\train_autoaim_fast.py --init_actor logs/autoaim_bc.pt ...
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from importlib import metadata
from pathlib import Path

import torch

THIS = Path(__file__).resolve().parent
REPO = THIS.parents[1]
sys.path.insert(0, str(THIS))

from isaaclab_rl.rsl_rl import (  # noqa: E402
    RslRlPpoActorCriticCfg, handle_deprecated_rsl_rl_cfg)
from rsl_rl.models import MLPModel  # noqa: E402

from autoaim_vec import DrCfg  # noqa: E402
from autoaim_vecenv import AutoAimVecEnv  # noqa: E402
from train_autoaim_fast import obs_proportional  # noqa: E402


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="BC warm start for the RM auto-aim actor")
    p.add_argument("--num_envs", type=int, default=512)
    p.add_argument("--rollout_steps", type=int, default=400)
    p.add_argument("--epochs", type=int, default=30)
    p.add_argument("--batch_size", type=int, default=4096)
    p.add_argument("--learning_rate", type=float, default=1.0e-3)
    p.add_argument("--episode_seconds", type=float, default=6.0)
    p.add_argument("--reward_scale", type=float, default=0.1)
    p.add_argument("--spin_scale", type=float, default=0.6,
                   help="collect over a mixed spin range (curriculum mid-point by default)")
    p.add_argument("--teacher_k", type=float, default=2.0)
    p.add_argument("--teacher_tol", type=float, default=0.02)
    p.add_argument("--no_dr", action="store_true")
    p.add_argument("--seed", type=int, default=7)
    p.add_argument("--device", type=str, default="cuda" if torch.cuda.is_available() else "cpu")
    p.add_argument("--out", type=str, default=str(REPO / "logs" / "isaac_autoaim" / "autoaim_bc.pt"))
    return p.parse_args()


def collect(env: AutoAimVecEnv, steps: int, k: float, tol: float):
    obs_list, act_list, err = [], [], 0.0
    env.reset()
    for _ in range(steps):
        td = env.get_observations()
        a = obs_proportional(env, k=k, tol=tol)
        obs_list.append(td["policy"].clone())
        act_list.append(a.clone())
        env.step(a)
        err += float(torch.rad2deg(env.core.aim_error_rad()).mean())
    hits, shots = env.core.total_hits, env.core.total_shots
    return (torch.cat(obs_list), torch.cat(act_list),
            {"teacher_aim_err_deg": err / steps, "teacher_hits": hits,
             "teacher_shots": shots, "teacher_hit_rate": hits / max(shots, 1.0)})


def main() -> None:
    args = parse_args()
    torch.manual_seed(args.seed)
    env = AutoAimVecEnv(num_envs=args.num_envs, device=args.device,
                        dr=DrCfg(enabled=not args.no_dr), seed=args.seed,
                        episode_seconds=args.episode_seconds, reward_scale=args.reward_scale)
    env.core.spin_scale = args.spin_scale
    t0 = time.perf_counter()
    obs, act, teacher = collect(env, args.rollout_steps, args.teacher_k, args.teacher_tol)
    print(f"[bc] teacher rollout: {obs.shape[0]} samples in {time.perf_counter() - t0:.1f}s "
          + json.dumps(teacher), flush=True)
    cfg = RslRlPpoActorCriticCfg(init_noise_std=0.15, actor_hidden_dims=[256, 128, 64],
                                 critic_hidden_dims=[256, 128, 64], activation="elu")
    cfg_dict = handle_deprecated_rsl_rl_cfg(
        __import__("isaaclab_rl.rsl_rl", fromlist=["RslRlOnPolicyRunnerCfg"])
        .RslRlOnPolicyRunnerCfg(seed=args.seed, device=args.device, num_steps_per_env=24,
                                max_iterations=1, obs_groups={"actor": ["policy"],
                                                               "critic": ["policy"]},
                                policy=cfg),
        metadata.version("rsl-rl-lib"),
    ).to_dict()
    sample = env.get_observations().to(args.device)
    samples = obs.shape[0]
    obs = obs.to(args.device)
    act = act.to(args.device)
    actor_cfg = {k: v for k, v in cfg_dict["actor"].items() if k != "class_name"}
    actor = MLPModel(sample, {"actor": ["policy"], "critic": ["policy"]}, "actor",
                     env.num_actions, **actor_cfg).to(args.device)
    opt = torch.optim.Adam(actor.parameters(), lr=args.learning_rate)
    n = obs.shape[0]
    for epoch in range(args.epochs):
        perm = torch.randperm(n, device=args.device)
        total = 0.0
        for i in range(0, n, args.batch_size):
            idx = perm[i:i + args.batch_size]
            batch = __import__("tensordict").TensorDict(
                {"policy": obs[idx]}, batch_size=[idx.numel()]).to(args.device)
            pred = actor(batch)
            # rates: regression; fire: binary classification (MSE on a +-1 bang-bang target just
            # averages towards 0 and the threshold than flips, which is why the first BC run only
            # agreed with the teacher on 32% of the fire decisions).
            target = act[idx]
            loss = (10.0 * torch.nn.functional.mse_loss(pred[:, :2], target[:, :2])
                    + torch.nn.functional.binary_cross_entropy_with_logits(
                        pred[:, 2], (target[:, 2] + 1.0) * 0.5))
            opt.zero_grad()
            loss.backward()
            opt.step()
            total += float(loss) * idx.numel()
        if epoch % 5 == 4 or epoch == 0:
            print(f"[bc] epoch {epoch + 1}/{args.epochs} mse={total / n:.5f}", flush=True)
    with torch.inference_mode():
        idx = torch.randperm(n, device=args.device)[:4096]
        batch = __import__("tensordict").TensorDict(
            {"policy": obs[idx]}, batch_size=[idx.numel()]).to(args.device)
        pred = actor(batch)
        agree = float(((pred[:, 2] > 0) == (act[idx, 2] > 0)).float().mean())
        rate_mae = float((pred[:, :2] - act[idx, :2]).abs().mean())
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    torch.save({"actor": actor.state_dict(), "meta": {"teacher": teacher, "args": vars(args)}},
               args.out)
    print(f"[bc] saved {args.out} (fire-agreement {agree:.3f}, rate-mae {rate_mae:.4f}, "
          f"samples {n})", flush=True)


if __name__ == "__main__":
    main()
