r"""Out-of-distribution robustness of the shipped policy: does it hold up outside the DR it trained on?

The training DR ranges are the measured ones (see docs/AUTOAIM_DR_FROM_REAL_LOGS.md).  A policy that
is only good *inside* that box is not the "works in any situation" model the task asks for, so this
script re-runs the deterministic policy on deliberately harsher conditions -- faster spin, more
latency, a weaker/stickier gimbal, a slower bullet -- and reports the damage.

    .venv-isaaclab\Scripts\python.exe isaac\autoaim\bench_autoaim_ood.py ^
        --checkpoint logs\isaac_autoaim\2026-09-22_20-09-47_autoaim_rl_v5\model_100.pt
"""

from __future__ import annotations

import argparse
import dataclasses
import sys
from pathlib import Path

import torch

THIS = Path(__file__).resolve().parent
sys.path.insert(0, str(THIS))

from autoaim_core import AutoAimConfig  # noqa: E402
from autoaim_vec import DrCfg  # noqa: E402
from autoaim_vecenv import AutoAimVecEnv, obs_proportional  # noqa: E402
from rsl_rl.models import MLPModel  # noqa: E402
from tensordict import TensorDict  # noqa: E402


def build_actor(obs_dim: int, hidden=(256, 128, 64)):
    from isaaclab_rl.rsl_rl import (RslRlOnPolicyRunnerCfg, RslRlPpoActorCriticCfg,
                                    handle_deprecated_rsl_rl_cfg)
    from importlib import metadata
    cfg = RslRlOnPolicyRunnerCfg(
        seed=0, device="cpu", num_steps_per_env=24, max_iterations=1,
        obs_groups={"actor": ["policy"], "critic": ["policy"]},
        policy=RslRlPpoActorCriticCfg(init_noise_std=0.02, actor_hidden_dims=list(hidden),
                                      critic_hidden_dims=list(hidden), activation="elu"))
    d = handle_deprecated_rsl_rl_cfg(cfg, metadata.version("rsl-rl-lib")).to_dict()
    actor_cfg = {k: v for k, v in d["actor"].items() if k != "class_name"}
    sample = TensorDict({"policy": torch.zeros(2, obs_dim)}, batch_size=[2])
    return MLPModel(sample, {"actor": ["policy"], "critic": ["policy"]}, "actor", 3, **actor_cfg)


def load_actor(path: str, obs_dim: int):
    ck = torch.load(path, map_location="cpu", weights_only=False)
    sd = ck.get("actor", ck.get("actor_state_dict"))
    actor = build_actor(obs_dim)
    actor.load_state_dict(sd, strict=False)
    actor.eval()
    return actor


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", default=str(
        THIS.parents[1] / "logs" / "isaac_autoaim" / "2026-09-22_20-09-47_autoaim_rl_v5"
        / "model_100.pt"))
    ap.add_argument("--num_envs", type=int, default=1024)
    ap.add_argument("--steps", type=int, default=600)
    ap.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    ap.add_argument("--obs_history", type=int, default=1)
    ap.add_argument("--residual_aim", action="store_true",
                    help="the actor is a residual on the analytic base law (env must add it)")
    ap.add_argument("--teacher", action="store_true",
                    help="evaluate the analytic fire control instead of a policy (baseline row)")
    args = ap.parse_args()

    base = DrCfg(enabled=True)
    conditions = [
        ("in-distribution (trained DR)", base, 1.0, {}),
        ("spin x1.3 (up to 18 rad/s)", base, 1.3, {}),
        ("latency 150 ms (vs 120 max)", dataclasses.replace(
            base, latency_s=(0.15, 0.15), update_hz=(20.0, 20.0)), 1.0, {}),
        ("weak gimbal (0.35 N.m, 3 N.m/s)", dataclasses.replace(
            base, torque_max_yaw=(0.35, 0.35), torque_max_pitch=(0.25, 0.25),
            torque_slew_yaw=(3.0, 3.0), torque_slew_pitch=(2.0, 2.0)), 1.0, {}),
        ("sticky + heavy (stiction 0.12, J 8e-3)", dataclasses.replace(
            base, stiction_yaw=(0.12, 0.12), stiction_pitch=(0.20, 0.20),
            friction_yaw=(0.06, 0.06), friction_pitch=(0.12, 0.12),
            j_yaw=(0.008, 0.008), j_pitch=(0.010, 0.010)), 1.0, {}),
        ("wrong calibration: real 20 vs set 25", dataclasses.replace(
            base, bullet_speed_nominal=(25.0, 25.0), bullet_speed_spread=(0.20, 0.20)), 1.0, {}),
        ("worst case: all of the above", dataclasses.replace(
            base, latency_s=(0.15, 0.15), update_hz=(20.0, 20.0),
            torque_max_yaw=(0.35, 0.35), torque_max_pitch=(0.25, 0.25),
            torque_slew_yaw=(3.0, 3.0), torque_slew_pitch=(2.0, 2.0),
            stiction_yaw=(0.12, 0.12), friction_yaw=(0.06, 0.06),
            bullet_speed_spread=(0.20, 0.20)), 1.3, {}),
        ("camera: narrow 30 deg / 1920 px", dataclasses.replace(
            base, fov_h_deg=(30.0, 30.0), image_px=(1920.0, 1920.0)), 1.0, {}),
        ("camera: wide 70 deg / 640 px", dataclasses.replace(
            base, fov_h_deg=(70.0, 70.0), image_px=(640.0, 640.0)), 1.0, {}),
        ("OOD point-blank 0.25-0.35 m", base, 1.0,
         {"target_distance_min_m": 0.25, "target_distance_max_m": 0.35}),
        ("OOD far 8-12 m", base, 1.0,
         {"target_distance_min_m": 8.0, "target_distance_max_m": 12.0}),
        ("extreme spin x2 (up to 28 rad/s)", base, 2.0, {}),
        ("+ 2.5 s sensor outage + 10 Hz camera", dataclasses.replace(
            base, update_hz=(10.0, 10.0), loss_dur_s=(1.5, 2.5), hold_last_s=(0.3, 0.6)), 1.0, {}),
    ]
    actor = None
    print(f"{'condition':38s} {'hit_rate':>9s} {'hits/env/ep':>12s} {'aim_err(deg)':>13s}")
    for label, dr, spin, overrides in conditions:
        cfg = dataclasses.replace(AutoAimConfig(), **overrides) if overrides else AutoAimConfig()
        env = AutoAimVecEnv(num_envs=args.num_envs, device=args.device, dr=dr, seed=23,
                            reward_scale=0.05, obs_history=args.obs_history,
                            residual_aim=(False if args.teacher else args.residual_aim), config=cfg)
        env.core.spin_scale = spin
        if actor is None and not args.teacher:
            actor = load_actor(args.checkpoint, env.core.obs_dim * args.obs_history).to(args.device)
        env.reset()
        h0, s0, err = env.core.total_hits, env.core.total_shots, 0.0
        with torch.inference_mode():
            for _ in range(args.steps):
                if args.teacher:
                    a = obs_proportional(env, k=4.0, tol=0.02)
                else:
                    a = actor(env.get_observations().to(args.device)).clamp(-1.0, 1.0)
                env.step(a)
                err += float(torch.rad2deg(env.core.aim_error_rad()).mean())
        hits, shots = env.core.total_hits - h0, env.core.total_shots - s0
        eps = args.num_envs * args.steps / env.core.max_episode_steps
        print(f"{label:38s} {hits / max(shots, 1.0):9.4f} {hits / eps:12.2f} "
              f"{err / args.steps:13.2f}", flush=True)


if __name__ == "__main__":
    main()
