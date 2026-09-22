r"""What is actually achievable once the real-robot limits are in the loop?

The recording in ``refs/polar-upper-computer-control`` says the gimbal only does 1.6-2.8 rad/s
against a 2-14 rad/s spinning ring, so *chasing the plate can never work*: the plate outruns the
axis by 3-5x.  The real tactic is to hold the bore on one point of the armour circle and fire when
a plate is about to sweep through it (the plate is ~0.135 m wide and moves at 0.32*omega, i.e. the
hit window is ~50 ms at 8 rad/s -- five 100 Hz control steps).

This script measures three reference controllers on the same episodes, with domain randomisation
on (default) or off:

    idle      -- never fire (reward floor)
    chase     -- continuously command the rate that nulls the intercept error
    hold+fire -- keep the bore still, fire when the intercept is aligned

    .venv-isaaclab\Scripts\python.exe isaac\autoaim\bench_autoaim_dr.py
"""

from __future__ import annotations

import sys
from pathlib import Path

import torch

sys.path.insert(0, str(Path(__file__).resolve().parent))

from autoaim_vec import DrCfg, VecAutoAimCore  # noqa: E402


def run(name: str, mode: str, num_envs: int, steps: int, device: str, dr: DrCfg,
        tol: float = 0.012, fire_every: int = 2) -> dict:
    core = VecAutoAimCore(num_envs, device=device, seed=7, dr=dr)
    core.reset()
    ar = torch.arange(num_envs, device=core.device)
    for _ in range(steps):
        aim = core.intercept_point()[0] - core._muzzle()
        yaw_d = torch.atan2(aim[:, 1], aim[:, 0])
        pitch_d = torch.atan2(aim[:, 2], aim[:, :2].norm(dim=-1))
        dy = torch.remainder(yaw_d - core.yaw + torch.pi, 2.0 * torch.pi) - torch.pi
        dp = pitch_d - core.pitch
        aligned = (dy.abs() < tol) & (dp.abs() < tol) & (ar % fire_every == 0)
        fire = torch.where(aligned, 1.0, -1.0)
        if mode == "idle":
            cmd = torch.stack((torch.zeros_like(fire), torch.zeros_like(fire), -torch.ones_like(fire)), dim=-1)
        elif mode == "hold":
            cmd = torch.stack((torch.zeros_like(fire), torch.zeros_like(fire), fire), dim=-1)
        else:
            cmd = torch.stack((dy * 3.0, dp * 3.0, fire), dim=-1)
        core.step(cmd)
    shots = core.shots.sum().clamp_min(1.0)
    return {
        "runner": name,
        "hit_rate": float(core.hits.sum() / shots),
        "hits_per_env": float(core.hits.mean()),
        "shots_per_env": float(core.shots.mean()),
        "episode_reward": float(core.ep_reward.mean()),
        "reward_per_step": float(core.ep_reward.mean()) / steps,
        "aim_err_deg": float(torch.rad2deg(core.aim_error_rad()).mean()),
    }


def main() -> None:
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    n = 1024 if dev == "cuda" else 64
    for label, dr in (("DR ON (measured real-robot limits)", DrCfg(enabled=True)),
                      ("DR OFF (clean analytic task)", DrCfg(enabled=False))):
        print(f"=== {label} | envs={n} steps=600 (6 s) ===")
        print(f"{'runner':10s} {'hit_rate':>9s} {'hits/env':>9s} {'shots/env':>10s} "
              f"{'ep_reward':>10s} {'rew/step':>9s} {'aim_err(deg)':>13s}")
        for name, mode in (("idle", "idle"), ("chase", "chase"), ("hold+fire", "hold")):
            r = run(name, mode, n, 600, dev, dr)
            print(f"{r['runner']:10s} {r['hit_rate']:9.3f} {r['hits_per_env']:9.2f} "
                  f"{r['shots_per_env']:10.2f} {r['episode_reward']:10.1f} "
                  f"{r['reward_per_step']:9.4f} {r['aim_err_deg']:13.2f}")


if __name__ == "__main__":
    main()
