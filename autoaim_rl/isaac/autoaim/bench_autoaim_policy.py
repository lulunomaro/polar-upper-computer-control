r"""Deterministic evaluation of any trained actor (MLP or LSTM) on the standard protocol.

    .venv-isaaclab\Scripts\python.exe isaac\autoaim\bench_autoaim_policy.py ^
        --checkpoint logs\isaac_autoaim\autoaim_bc_rnn.pt --rnn --num_envs 4096 --steps 600

Recurrent actors keep their hidden state inside the model (rsl_rl inference mode), so the rollout
resets it whenever an environment resets -- exactly what the deployment loop has to do too.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import torch
from tensordict import TensorDict

THIS = Path(__file__).resolve().parent
sys.path.insert(0, str(THIS))

from autoaim_vec import DrCfg  # noqa: E402
from autoaim_vecenv import AutoAimVecEnv  # noqa: E402


def build_actor(obs_dim: int, rnn: bool, hidden=(256, 128, 64), rnn_hidden: int = 128,
                rnn_type: str = "lstm"):
    from rsl_rl.models import MLPModel, RNNModel

    sample = TensorDict({"policy": torch.zeros(2, obs_dim)}, batch_size=[2])
    groups = {"actor": ["policy"], "critic": ["policy"]}
    dist = {"class_name": "GaussianDistribution", "init_std": 0.02, "std_type": "scalar"}
    if rnn:
        return RNNModel(sample, groups, "actor", 3, hidden_dims=[256, 128], activation="elu",
                        obs_normalization=False, distribution_cfg=dist, rnn_type=rnn_type,
                        rnn_hidden_dim=rnn_hidden, rnn_num_layers=1)
    return MLPModel(sample, groups, "actor", 3, hidden_dims=list(hidden), activation="elu",
                    obs_normalization=False, distribution_cfg=dist)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", required=True)
    ap.add_argument("--rnn", action="store_true")
    ap.add_argument("--rnn_hidden", type=int, default=128)
    ap.add_argument("--obs_history", type=int, default=1)
    ap.add_argument("--num_envs", type=int, default=4096)
    ap.add_argument("--steps", type=int, default=600)
    ap.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    ap.add_argument("--no_dr", action="store_true")
    args = ap.parse_args()

    env = AutoAimVecEnv(num_envs=args.num_envs, device=args.device,
                        dr=DrCfg(enabled=not args.no_dr), seed=43, reward_scale=0.05,
                        obs_history=args.obs_history)
    ck = torch.load(args.checkpoint, map_location="cpu", weights_only=False)
    sd = ck.get("actor", ck.get("actor_state_dict"))
    actor = build_actor(env.core.obs_dim * args.obs_history, args.rnn, rnn_hidden=args.rnn_hidden)
    actor.load_state_dict(sd, strict=False)
    actor.to(args.device).eval()
    if hasattr(actor, "rnn"):
        actor.rnn.reset()
    env.reset()
    h0, s0, err, rew = env.core.total_hits, env.core.total_shots, 0.0, 0.0
    with torch.inference_mode():
        for _ in range(args.steps):
            a = actor(env.get_observations().to(args.device)).clamp(-1.0, 1.0)
            _, r, done, _ = env.step(a)
            if hasattr(actor, "reset"):
                actor.reset(done)
            err += float(torch.rad2deg(env.core.aim_error_rad()).mean())
            rew += float(r.mean())
    hits, shots = env.core.total_hits - h0, env.core.total_shots - s0
    eps = args.num_envs * args.steps / env.core.max_episode_steps
    print(f"[policy] {Path(args.checkpoint).name} rnn={args.rnn} hist={args.obs_history} "
          f"envs={args.num_envs} steps={args.steps} -> hit_rate={hits / max(shots, 1.0):.4f} "
          f"hits/env/ep={hits / eps:.2f} reward/step={rew / args.steps:.5f} "
          f"aim_err_deg={err / args.steps:.2f}")


if __name__ == "__main__":
    main()
