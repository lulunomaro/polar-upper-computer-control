r"""Solvability + throughput envelope of the batched auto-aim task (torch only, no Isaac).

Runs one *analytic* controller -- model-based intercept, fire when the bore is within 0.01 rad
and the fire slot is free -- over a range of target spin rates and reports the hit rate.  This is
the baseline a PPO policy has to beat, and it is what motivates the spin curriculum: at 14 rad/s
with the 0.35 Hz wobble even a good tracker only converts ~1 shot in 6.

    .venv-isaaclab\Scripts\python.exe isaac\autoaim\bench_autoaim_vec.py
"""

from __future__ import annotations

import math
import sys
import time
from pathlib import Path

import torch

sys.path.insert(0, str(Path(__file__).resolve().parent))

from autoaim_core import AutoAimConfig  # noqa: E402
from autoaim_vec import VecAutoAimCore  # noqa: E402


def run(case: str, num_envs: int = 512, steps: int = 600, device: str = "cuda", **cfg_kw) -> dict:
    cfg = AutoAimConfig(**cfg_kw)
    core = VecAutoAimCore(num_envs, config=cfg, device=device, seed=2026)
    core.reset()
    ar = torch.arange(num_envs, device=core.device)
    t0 = time.perf_counter()
    for _ in range(steps):
        aim = core.intercept_point()[0] - core._muzzle()
        yaw_d = torch.atan2(aim[:, 1], aim[:, 0])
        pitch_d = torch.atan2(aim[:, 2], aim[:, :2].norm(dim=-1))
        dy = torch.remainder(yaw_d - core.yaw + math.pi, 2.0 * math.pi) - math.pi
        dp = pitch_d - core.pitch
        aligned = (dy.abs() < 0.01) & (dp.abs() < 0.01) & (ar % 4 == 0)
        core.step(torch.stack((dy * 2.0, dp * 2.0, torch.where(aligned, 1.0, -1.0)), dim=-1))
    el = time.perf_counter() - t0
    hits = float(core.hits.sum())
    shots = float(core.shots.sum().clamp_min(1.0))
    return {
        "case": case,
        "hit_rate": hits / shots,
        "hits_per_env": float(core.hits.mean()),
        "shots_per_env": float(core.shots.mean()),
        "aim_error_rad": float(core.aim_error_rad().mean()),
        "env_steps_per_s": steps * num_envs / el,
    }


def main() -> None:
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    n = 512 if dev == "cuda" else 64
    cases = [
        ("spin 2 rad/s, no wobble", dict(spin_speed_min_rad_s=2.0, spin_speed_max_rad_s=2.0, spin_modulation_hz=0.0, spin_flip_prob_per_s=0.0)),
        ("spin 4 rad/s, no wobble", dict(spin_speed_min_rad_s=4.0, spin_speed_max_rad_s=4.0, spin_modulation_hz=0.0, spin_flip_prob_per_s=0.0)),
        ("spin 8 rad/s, no wobble", dict(spin_speed_min_rad_s=8.0, spin_speed_max_rad_s=8.0, spin_modulation_hz=0.0, spin_flip_prob_per_s=0.0)),
        ("spin 14 rad/s, no wobble", dict(spin_speed_min_rad_s=14.0, spin_speed_max_rad_s=14.0, spin_modulation_hz=0.0, spin_flip_prob_per_s=0.0)),
        ("2-8 rad/s + 0.35 Hz wobble", dict(spin_speed_min_rad_s=2.0, spin_speed_max_rad_s=8.0)),
        ("2-14 rad/s + wobble + flips (production)", dict()),
    ]
    print(f"device={dev} num_envs={n} steps=600 (6 s episodes)")
    print(f"{'case':44s} {'hit_rate':>9s} {'hits/env':>9s} {'shots/env':>10s} {'err(rad)':>9s} {'env-steps/s':>12s}")
    for name, kw in cases:
        r = run(name, num_envs=n, device=dev, **kw)
        print(
            f"{r['case']:44s} {r['hit_rate']:9.3f} {r['hits_per_env']:9.2f} "
            f"{r['shots_per_env']:10.2f} {r['aim_error_rad']:9.4f} {r['env_steps_per_s']:12,.0f}"
        )


if __name__ == "__main__":
    main()
