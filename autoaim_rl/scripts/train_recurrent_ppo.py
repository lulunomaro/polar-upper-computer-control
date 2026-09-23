"""Train the recurrent PPO policy on the vectorised chain (goal §17/§18).

    python scripts/train_recurrent_ppo.py --iterations 200 --num-envs 256

Writes ``checkpoints/best_actor.pt`` and ``evaluation/reports/rl_train.json``; the JSON contains
the per-scenario hit rate (stationary / 5 / 10 / 15 / 20 rad/s), because the goal is explicit that
an overall hit rate without the breakdown is meaningless (§18).
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.config import load_config                     # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv   # noqa: E402
from policies.networks import NetworkCfg, RecurrentActorCritic       # noqa: E402
from policies.ppo import PpoCfg, RecurrentPPO                        # noqa: E402


def scenario_sweep(ppo: RecurrentPPO, spins=(0.0, 5.0, 10.0, 15.0, 20.0),
                   steps: int = 200, num_envs: int = 128, seed: int = 11) -> dict:
    out = {}
    for spin in spins:
        cfg = ChainVecCfg(spin_rad_s=(spin, spin), episode_seconds=steps / 100.0)
        env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=seed, device=ppo.device)
        env.reset()
        info = {}
        for _ in range(steps):
            obs = torch.as_tensor(env._obs(), device=ppo.device, dtype=torch.float32)
            critic = torch.as_tensor(env._critic_obs(obs), device=ppo.device, dtype=torch.float32)
            with torch.no_grad():
                action, _, _, _ = ppo.policy.act(obs, critic, deterministic=True)
            _, _, _, _, _, info = env.step(action.cpu().numpy())
        out[f"spin_{spin:g}_rad_s"] = {"hit_rate": info["hit_rate"], "shots": info["shots"],
                                       "hits": info["hits"], "aim_error_deg": info["aim_error_deg"]}
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--iterations", type=int, default=200)
    ap.add_argument("--num-envs", type=int, default=256)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    ap.add_argument("--out", default=str(ROOT / "evaluation" / "reports" / "rl_train.json"))
    ap.add_argument("--checkpoint", default=str(ROOT / "checkpoints" / "best_actor.pt"))
    # ablation switches: reproduce the v2 recipe (absolute action, random aim head) exactly
    ap.add_argument("--absolute_action", action="store_true",
                    help="disable the analytic-lead base: the policy emits the whole hit point")
    ap.add_argument("--random_init_aim", action="store_true",
                    help="do not zero-init the aim head (v2 recipe)")
    args = ap.parse_args(argv)

    rl = load_config("rl")
    torch.manual_seed(args.seed)
    np.random.seed(args.seed)
    cfg = ChainVecCfg(residual_on_analytic_lead=not args.absolute_action)
    env = ChainVecEnv(num_envs=args.num_envs, cfg=cfg, seed=args.seed, device=args.device)
    net_cfg = NetworkCfg(obs_dim=env.obs_dim, critic_obs_dim=env.critic_obs_dim,
                         gru_hidden=int(rl["gru_hidden_size"]),
                         feature_mlp=tuple(rl["feature_mlp"]),
                         head_hidden=tuple(int(h) for h in rl["aim_head"][:-1]))
    policy = RecurrentActorCritic(net_cfg, zero_init_aim=not args.random_init_aim)
    ppo = RecurrentPPO(policy, PpoCfg(learning_rate=float(rl["learning_rate"]),
                                      gamma=float(rl["gamma"]),
                                      gae_lambda=float(rl["gae_lambda"]),
                                      clip_range=float(rl["clip_range"]),
                                      entropy_coef=float(rl["entropy_coef"]),
                                      value_loss_coef=float(rl["value_loss_coef"]),
                                      epochs=int(rl["epochs"]),
                                      rollout_length=int(rl["rollout_length"]),
                                      max_grad_norm=float(rl["max_grad_norm"]),
                                      normalize_advantage=bool(rl["normalize_advantage"])),
                          device=args.device)
    before = scenario_sweep(ppo)
    t0 = time.perf_counter()
    history = []
    log_path = Path(args.out).with_suffix(".history.jsonl")
    log_path.parent.mkdir(parents=True, exist_ok=True)
    for chunk in range(args.iterations):
        history.extend(ppo.train(env, iterations=1, reset_env=(chunk == 0)))
        entry = history[-1]
        if chunk % 10 == 0 or chunk == args.iterations - 1:
            info = env._info()
            # the chunk's own counter restarts at 1, so log the *global* iteration
            line = {"iteration": len(history), "mean_reward": entry["mean_reward"],
                    "policy_loss": entry["policy_loss"], "value_loss": entry["value_loss"],
                    "kl": entry["kl"], "train_hit_rate": info["hit_rate"],
                    "wall_s": time.perf_counter() - t0}
            with log_path.open("a", encoding="utf8") as handle:     # survives an interrupted run
                handle.write(json.dumps(line) + "\n")
            print(f"[rl] iter {entry['iteration']:4d} reward={entry['mean_reward']:+.4f} "
                  f"hit={info['hit_rate']:.3f} kl={entry['kl']:+.4f} "
                  f"t={line['wall_s']:.0f}s", flush=True)
    wall = time.perf_counter() - t0
    after = scenario_sweep(ppo)
    ppo.save(args.checkpoint, net_cfg)
    report = {
        "iterations": args.iterations,
        "num_envs": args.num_envs,
        "seed": args.seed,
        "device": str(args.device),
        "wall_s": wall,
        "iterations_per_s": args.iterations / max(wall, 1e-9),
        "train_history_tail": history[-5:],
        "scenarios_before_training": before,
        "scenarios_after_training": after,
        "network": {"obs_dim": env.obs_dim, "critic_obs_dim": env.critic_obs_dim,
                    "gru_hidden": net_cfg.gru_hidden},
        "checkpoint": args.checkpoint,
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    print("[rl] " + json.dumps({k: report[k] for k in
                                ("iterations", "wall_s", "iterations_per_s")}, indent=2))
    for name in before:
        print(f"[rl] {name:16s} before={before[name]['hit_rate']:.3f} "
              f"after={after[name]['hit_rate']:.3f} shots={after[name]['shots']:.1f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
