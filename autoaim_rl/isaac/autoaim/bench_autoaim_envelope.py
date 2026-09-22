r"""Performance envelope of the shipped policy: hit rate vs target spin rate and range.

Runs exactly one 6 s episode (599 control steps, no auto-reset) and bins the per-environment result
by the target's spin and distance.  This is the "when can I trust the auto-aim" table.

    .venv-isaaclab\Scripts\python.exe isaac\autoaim\bench_autoaim_envelope.py ^
        --checkpoint logs\isaac_autoaim\2026-09-22_20-42-03_autoaim_rl_v7_s7\model_50.pt --obs_history 5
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
from bench_autoaim_ood import load_actor  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", required=True)
    ap.add_argument("--obs_history", type=int, default=1)
    ap.add_argument("--num_envs", type=int, default=4096)
    ap.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    args = ap.parse_args()

    env = AutoAimVecEnv(num_envs=args.num_envs, device=args.device, dr=DrCfg(enabled=True),
                        seed=101, reward_scale=0.05, obs_history=args.obs_history)
    actor = load_actor(args.checkpoint, env.core.obs_dim * args.obs_history).to(args.device)
    env.reset()
    ep = env.core.max_episode_steps
    err = 0.0
    with torch.inference_mode():
        for _ in range(ep - 1):                     # stop before truncation -> no resets
            a = actor(env.get_observations().to(args.device)).clamp(-1.0, 1.0)
            env.step(a)
            err += float(torch.rad2deg(env.core.aim_error_rad()).mean())
    spin = env.core.tgt_base.abs() * env.core.spin_scale
    dist = env.core.tgt_dist
    hits, shots = env.core.hits, env.core.shots
    print(f"episode: {ep - 1} steps, mean aim error {err / (ep - 1):.2f} deg, "
          f"overall hit rate {float(hits.sum() / shots.sum().clamp_min(1.0)):.4f}, "
          f"hits/env {float(hits.mean()):.2f}")
    print(f"{'spin bucket (rad/s)':24s} {'envs':>6s} {'hit_rate':>9s} {'hits/env':>9s}")
    edges = [0.0, 4.0, 6.0, 8.0, 10.0, 12.0, 15.0]
    for lo, hi in zip(edges[:-1], edges[1:]):
        m = (spin >= lo) & (spin < hi)
        if int(m.sum()) == 0:
            continue
        hr = float(hits[m].sum() / shots[m].sum().clamp_min(1.0))
        print(f"{f'{lo:.0f}-{hi:.0f}':24s} {int(m.sum()):6d} {hr:9.4f} {float(hits[m].mean()):9.2f}")
    print(f"{'range bucket (m)':24s} {'envs':>6s} {'hit_rate':>9s} {'hits/env':>9s}")
    redges = [3.0, 4.0, 5.0, 6.0, 7.0, 8.1]
    for lo, hi in zip(redges[:-1], redges[1:]):
        m = (dist >= lo) & (dist < hi)
        if int(m.sum()) == 0:
            continue
        hr = float(hits[m].sum() / shots[m].sum().clamp_min(1.0))
        print(f"{f'{lo:.0f}-{hi:.0f}':24s} {int(m.sum()):6d} {hr:9.4f} {float(hits[m].mean()):9.2f}")


if __name__ == "__main__":
    main()
