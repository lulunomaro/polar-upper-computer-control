r"""Evaluate an *ensemble* of residual policies (average their corrections, add the base law once).

    .venv-isaaclab\Scripts\python.exe isaac\autoaim\bench_autoaim_ensemble.py --obs_history 5 ^
        --checkpoints logs\a\model_50.pt,logs\b\model_50.pt,logs\c\model_50.pt

The three Isaac Lab seeds (42/7/11) landed at 41.4-42.0% individually; averaging their corrections
is the cheapest way to cut the seed variance without retraining anything.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import torch

THIS = Path(__file__).resolve().parent
sys.path.insert(0, str(THIS))

from autoaim_vec import DrCfg  # noqa: E402
from autoaim_vecenv import AutoAimVecEnv  # noqa: E402
from export_autoaim_onnx import build_actor  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoints", required=True, help="comma separated list")
    ap.add_argument("--obs_history", type=int, default=5)
    ap.add_argument("--num_envs", type=int, default=4096)
    ap.add_argument("--steps", type=int, default=600)
    ap.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    args = ap.parse_args()

    env = AutoAimVecEnv(num_envs=args.num_envs, device=args.device, dr=DrCfg(enabled=True),
                        seed=43, reward_scale=0.05, obs_history=args.obs_history,
                        residual_aim=True)          # env supplies the base law, we average residuals
    actors = []
    for path in args.checkpoints.split(","):
        path = path.strip()
        ck = torch.load(path, map_location="cpu", weights_only=False)
        sd = ck.get("actor", ck.get("actor_state_dict"))
        _, actor = build_actor(env.core.obs_dim * args.obs_history, [256, 128, 64], "elu")
        actor.load_state_dict(sd, strict=False)
        actors.append(actor.to(args.device).eval())
    env.reset()
    h0, s0, err, rew = env.core.total_hits, env.core.total_shots, 0.0, 0.0
    with torch.inference_mode():
        for _ in range(args.steps):
            obs = env.get_observations().to(args.device)
            act = torch.stack([a(obs).clamp(-1.0, 1.0) for a in actors], dim=0).mean(dim=0)
            _, r, _, _ = env.step(act)
            err += float(torch.rad2deg(env.core.aim_error_rad()).mean())
            rew += float(r.mean())
    hits, shots = env.core.total_hits - h0, env.core.total_shots - s0
    eps = args.num_envs * args.steps / env.core.max_episode_steps
    print(f"[ensemble] n={len(actors)} envs={args.num_envs} steps={args.steps} "
          f"hit_rate={hits / max(shots, 1.0):.4f} hits/env/ep={hits / eps:.2f} "
          f"reward/step={rew / args.steps:.5f} aim_err_deg={err / args.steps:.2f}")


if __name__ == "__main__":
    main()
