r"""Sweep the analytic fire-control teacher (gain / firing tolerance) under the real-robot DR.

The teacher is what the neural policy gets distilled from, so its own tuning sets the bar.  It
uses only the 50-D observation (measured plate state + the ballistic lead the real fire control
would compute) -- no ground truth -- so everything it achieves is reachable by the student.

    .venv-isaaclab\Scripts\python.exe isaac\autoaim\bench_teacher.py
"""

from __future__ import annotations

import sys
from pathlib import Path

import torch

sys.path.insert(0, str(Path(__file__).resolve().parent))

from autoaim_vec import DrCfg  # noqa: E402
from autoaim_vecenv import AutoAimVecEnv  # noqa: E402
from train_autoaim_fast import obs_proportional  # noqa: E402


def trial(k: float, tol: float, no_dr: bool = False, num_envs: int = 512,
          steps: int = 400, device: str = "cuda", tol_mode: str = "fixed",
          tol_frac: float = 0.8) -> dict:
    env = AutoAimVecEnv(num_envs=num_envs, device=device, dr=DrCfg(enabled=not no_dr), seed=5,
                        reward_scale=0.1)
    env.reset()
    h0, s0 = env.core.total_hits, env.core.total_shots
    rew = 0.0
    err = 0.0
    with torch.inference_mode():
        for _ in range(steps):
            a = obs_proportional(env, k=k, tol=tol, tol_mode=tol_mode, tol_frac=tol_frac)
            _, r, _, _ = env.step(a)
            rew += float(r.mean())
            err += float(torch.rad2deg(env.core.aim_error_rad()).mean())
    hits, shots = env.core.total_hits - h0, env.core.total_shots - s0
    return {"k": k, "tol": tol, "tol_mode": tol_mode, "hit_rate": hits / max(shots, 1.0), "hits": hits, "shots": shots,
            "reward_per_step": rew / steps, "aim_err_deg": err / steps,
            "hits_per_env_episode": hits / (num_envs * steps / env.core.max_episode_steps)}


def main() -> None:
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    best = None
    print(f"{'k':>5s} {'tol':>6s} {'hit_rate':>9s} {'hits/env/ep':>12s} {'reward/step':>12s} {'aim_err(deg)':>12s}")
    for tol in (0.004, 0.008, 0.015, 0.03):
        for k in (1.0, 2.0, 4.0, 8.0):
            r = trial(k, tol, device=dev)
            print(f"{r['k']:5.1f} {r['tol']:6.3f} {r['hit_rate']:9.3f} "
                  f"{r['hits_per_env_episode']:12.2f} {r['reward_per_step']:12.5f} "
                  f"{r['aim_err_deg']:12.2f}", flush=True)
            if best is None or r["hit_rate"] > best["hit_rate"]:
                best = r
    print("[teacher] best: " + str(best), flush=True)


if __name__ == "__main__":
    main()
