r"""Where is the remaining hit rate lost?  Turn one DR factor off at a time and measure.

Reference points: the analytic teacher scores ~37% under the full measured DR, while a controller
that is allowed the *ground-truth* intercept reaches ~50%.  This script attributes the gap:

    perception noise / latency+camera hold / dropout+false targets / gimbal torque+lag

    .venv-isaaclab\Scripts\python.exe isaac\autoaim\bench_autoaim_limit.py
"""

from __future__ import annotations

import dataclasses
import sys
from pathlib import Path

import torch

sys.path.insert(0, str(Path(__file__).resolve().parent))

from autoaim_vec import DrCfg, VecAutoAimCore  # noqa: E402
from autoaim_vecenv import obs_proportional  # noqa: E402
from autoaim_vecenv import AutoAimVecEnv  # noqa: E402


def rollout(env: AutoAimVecEnv, mode: str, steps: int, k: float = 4.0, tol: float = 0.02):
    env.reset()
    h0, s0 = env.core.total_hits, env.core.total_shots
    rew, err = 0.0, 0.0
    with torch.inference_mode():
        for _ in range(steps):
            if mode == "teacher":
                a = obs_proportional(env, k=k, tol=tol)
            else:                                  # ground-truth intercept controller
                aim = env.core.intercept_point()[0] - env.core._muzzle()
                dy = (torch.atan2(aim[:, 1], aim[:, 0]) - env.core.yaw + torch.pi) % (
                    2 * torch.pi) - torch.pi
                dp = torch.atan2(aim[:, 2], aim[:, :2].norm(dim=-1)) - env.core.pitch
                base = torch.rand(env.num_envs, device=env.device) < 0.5
                a = torch.stack(((dy * 4).clamp(-1, 1), (dp * 4).clamp(-1, 1),
                                 torch.where(base, 1.0, -1.0)), dim=-1)
            _, r, _, _ = env.step(a)
            rew += float(r.mean())
            err += float(torch.rad2deg(env.core.aim_error_rad()).mean())
    hits, shots = env.core.total_hits - h0, env.core.total_shots - s0
    return {"hit_rate": hits / max(shots, 1.0), "hits/env/ep": hits / (
        env.num_envs * steps / env.core.max_episode_steps), "reward/step": rew / steps,
        "aim_err_deg": err / steps}


def main() -> None:
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    n, steps = 512, 400
    base = DrCfg(enabled=True)
    cases = [
        ("full measured DR", base, "teacher"),
        ("- perception noise", dataclasses.replace(
            base, pos_sigma_m=(0.0, 0.0), angle_sigma_rad=(0.0, 0.0)), "teacher"),
        ("- latency + camera hold", dataclasses.replace(
            base, latency_s=(0.0, 0.0), update_hz=(100.0, 100.0)), "teacher"),
        ("- dropout / loss / false targets", dataclasses.replace(
            base, glitch_p=(0.0, 0.0), loss_per_s=(0.0, 0.0), false_per_s=(0.0, 0.0)), "teacher"),
        ("- gimbal torque / friction / lag", dataclasses.replace(
            base, torque_max_yaw=(1.5, 1.5), torque_max_pitch=(1.0, 1.0),
            torque_slew_yaw=(20.0, 20.0), torque_slew_pitch=(15.0, 15.0),
            j_yaw=(0.002, 0.002), j_pitch=(0.003, 0.003),
            friction_yaw=(0.0, 0.0), friction_pitch=(0.0, 0.0),
            stiction_yaw=(0.0, 0.0), stiction_pitch=(0.0, 0.0),
            gravity_torque_pitch=(0.0, 0.0), vel_bandwidth_hz=(15.0, 15.0),
            yaw_rate_max=(3.0, 3.0), pitch_rate_max=(2.5, 2.5)), "teacher"),
        ("ground-truth intercept (oracle)", base, "oracle"),
    ]
    print(f"{'case':34s} {'hit_rate':>9s} {'hits/env/ep':>12s} {'reward/step':>12s} {'aim_err(deg)':>13s}")
    for label, dr, mode in cases:
        env = AutoAimVecEnv(num_envs=n, device=dev, dr=dr, seed=5, reward_scale=0.05)
        r = rollout(env, mode, steps)
        print(f"{label:34s} {r['hit_rate']:9.4f} {r['hits/env/ep']:12.2f} "
              f"{r['reward/step']:12.5f} {r['aim_err_deg']:13.2f}", flush=True)


if __name__ == "__main__":
    main()
