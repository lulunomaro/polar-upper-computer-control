"""Goal §22 acceptance table: the same frozen policy across the scenario list, twin vs MuJoCo.

    python scripts/sim2sim_acceptance_table.py --checkpoint checkpoints/best_actor_v27_spin25_s7.pt \
        --onnx exports/actor_v27_spin25_s7.onnx

Rows follow the goal's list (Static, Translation, 5/10/15/20 rad/s, Spin + move, Spin reversal,
PnP dropout, High latency, Low bullet speed, High inertia).  Every row runs the *policy* and its
own delta=0 ablation in both engines, so the table answers "how much of the twin's performance
survives the engine change" per scenario rather than on average.

High inertia needs a modified MuJoCo asset (the MJCF inertia is baked in), so that row is reported
for the twin only and marked as such -- modifying the delivered asset is out of scope here.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
from pathlib import Path
import sys

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from final_comparison import rl_action_fn                                  # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv         # noqa: E402
from policies.networks import NetworkCfg, RecurrentActorCritic             # noqa: E402
from simsim_mujoco.sim2sim_eval import BaselinePolicy, OnnxPolicy, run_scenario  # noqa: E402


def twin_run(policy, cfg_kwargs: dict, steps: int = 200, num_envs: int = 128, seeds=(1, 2, 3)):
    out = []
    for seed in seeds:
        cfg = ChainVecCfg(episode_seconds=steps / ChainVecCfg().control_hz,
                          base_lead=twin_run.base_lead, near_frac=twin_run.near_frac,
                          far_frac=twin_run.far_frac, **cfg_kwargs)
        env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=seed, device="cpu")
        env.reset()
        fn = rl_action_fn(policy, memory=True)
        info = {}
        for _ in range(steps):
            _, _, _, _, _, info = env.step(fn(env))
        out.append({"hit_rate": float(info["hit_rate"]), "shots": float(info["shots"]),
                    "hits_per_episode": float(info["hits"])})
    return {k: float(np.mean([r[k] for r in out])) for k in out[0]}


def twin_zero(policy, cfg_kwargs: dict, steps: int = 200, num_envs: int = 128, seeds=(1, 2, 3)):
    inner = rl_action_fn(policy, memory=True)

    def zeroed(env):
        action = np.asarray(inner(env)).copy()
        action[:, :3] = 0.0
        return action

    out = []
    for seed in seeds:
        cfg = ChainVecCfg(episode_seconds=steps / ChainVecCfg().control_hz,
                          base_lead=twin_zero.base_lead, near_frac=twin_zero.near_frac,
                          far_frac=twin_zero.far_frac, **cfg_kwargs)
        env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=seed, device="cpu")
        env.reset()
        info = {}
        for _ in range(steps):
            _, _, _, _, _, info = env.step(zeroed(env))
        out.append(float(info["hit_rate"]))
    return float(np.mean(out))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", required=True)
    ap.add_argument("--onnx", required=True)
    ap.add_argument("--out", default=str(ROOT / "evaluation" / "reports"
                                         / "sim2sim_acceptance.md"))
    ap.add_argument("--near_frac", type=float, default=0.0,
                    help="distance-bucket fraction the policy was trained with (must match)")
    ap.add_argument("--far_frac", type=float, default=0.0)
    ap.add_argument("--mujoco_seconds", type=float, default=2.0,
                    help="MuJoCo run length per row (6 s keeps the shot count ~50 per row)")
    ap.add_argument("--mujoco_seeds", type=int, nargs="+", default=[0, 1, 2],
                    help="MuJoCo rows are single runs of a few seconds, so one seed carries roughly "
                         "+-0.15 of shot noise on the hit rate; the row reports the mean over these "
                         "seeds (the twin side already averages 3 seeds x 128 envs)")
    ap.add_argument("--mujoco_distances", type=float, nargs="+", default=[5.0],
                    help="distances the MuJoCo row is evaluated at (mean over them).  The twin side "
                         "samples the range it was trained on, so an arm trained with --near_frac / "
                         "--far_frac buckets must be scored at more than one distance: pass e.g. "
                         "`1.0 5.0 9.5` for a far-bucket arm, otherwise the MuJoCo column is "
                         "measured at 5 m only and the two engines no longer get the same question.")
    ap.add_argument("--base_lead", default="ring", choices=("cv", "ring", "ring_track"),
                    help="base the policy corrects; must match training")
    args = ap.parse_args(argv)
    twin_run.near_frac = args.near_frac
    twin_run.far_frac = args.far_frac
    twin_run.base_lead = args.base_lead
    twin_zero.near_frac = args.near_frac
    twin_zero.far_frac = args.far_frac
    twin_zero.base_lead = args.base_lead
    payload = torch.load(args.checkpoint, map_location="cpu", weights_only=False)
    policy = RecurrentActorCritic(NetworkCfg(**payload["network"]))
    policy.load_state_dict(payload["policy"])
    policy.eval()
    rows = [
        ("Static", {"spin_rad_s": (0.0, 0.0)}, dict(spin_rad_s=0.0)),
        # both sides must describe the SAME target: the independent engine's (0, v, 0) is a purely
        # lateral constant velocity, so the twin's speed is pinned to it and its heading band closed to
        # zero.  Without this the twin sampled 0.5-5 m/s (mean 2.75) against a fixed 1.5 m/s, and the
        # row's gap mixed a scenario difference into what reads as an engine difference -- measured:
        # aligning them does NOT close the gap (0.083 twin against 0.223 MuJoCo at 1.5 m/s), so the
        # twins weakness is real, but the number has to mean one scenario either way.
        ("Translation", {"spin_rad_s": (0.0, 0.0), "target_motion": "cv",
                         "target_speed_mps": (1.5, 1.5), "target_heading_band_deg": 0.0},
         dict(spin_rad_s=0.0, target_velocity_mps=(0.0, 1.5, 0.0))),
        ("5 rad/s spin", {"spin_rad_s": (5.0, 5.0)}, dict(spin_rad_s=5.0)),
        ("10 rad/s spin", {"spin_rad_s": (10.0, 10.0)}, dict(spin_rad_s=10.0)),
        ("15 rad/s spin", {"spin_rad_s": (15.0, 15.0)}, dict(spin_rad_s=15.0)),
        ("20 rad/s spin", {"spin_rad_s": (20.0, 20.0)}, dict(spin_rad_s=20.0)),
        ("Spin + move", {"spin_rad_s": (10.0, 10.0), "target_motion": "cv",
                         "target_speed_mps": (1.0, 1.0), "target_heading_band_deg": 0.0},
         dict(spin_rad_s=10.0, target_velocity_mps=(0.0, 1.0, 0.0))),
        ("Spin reversal", {"spin_rad_s": (5.0, 5.0), "spin_flip_per_s": 1.0},
         dict(spin_rad_s=5.0, spin_accel_rad_s2=-5.0)),
        ("PnP dropout 10%", {"spin_rad_s": (10.0, 10.0), "dropout_p": 0.10},
         dict(spin_rad_s=10.0, dropout_p=0.10)),
        ("High latency 120 ms", {"spin_rad_s": (10.0, 10.0), "min_latency_s": 0.12,
                                 "max_latency_s": 0.12},
         dict(spin_rad_s=10.0, latency_ms=120.0)),
        ("Low bullet speed 18 m/s", {"spin_rad_s": (10.0, 10.0), "bullet_speed_mps": 18.0},
         dict(spin_rad_s=10.0, bullet_speed_mps=18.0)),
        ("High inertia (0.7-1.3x, twin only)", {"spin_rad_s": (10.0, 10.0), "dr_extra": True},
         None),
    ]
    lines = ["# Sim2Sim 验收表（goal §22）", "",
             f"检查点 `{Path(args.checkpoint).name}`、ONNX `{Path(args.onnx).name}`；"
             "两引擎同一冻结策略、同一门控、同一弹丸模型。", "",
             f"twin 侧 = 3 评估种子 x 128 环境 x 200 步；MuJoCo 侧 = {len(args.mujoco_seeds)} 个种子 x "
             f"{args.mujoco_seconds:g} s（每行 ~30-50 发，单种子噪声约 ±0.15，故取均值）。", "",
             "| 场景 | twin 命中率 | twin Δ≡0 | twin 命中/回合 | MuJoCo 命中率 | MuJoCo Δ≡0 | 引擎差 |",
             "|---|---|---|---|---|---|---|"]
    data: dict = {}
    for name, twin_kwargs, mj_kwargs in rows:
        t_hit = twin_run(policy, twin_kwargs)
        t_zero = twin_zero(policy, twin_kwargs)
        if mj_kwargs is None:
            mj_hit = mj_zero = None
        else:
            spin = float(mj_kwargs["spin_rad_s"])
            rest = {k: v for k, v in mj_kwargs.items() if k != "spin_rad_s"}
            mj_runs = [run_scenario(spin, OnnxPolicy(args.onnx), seconds=args.mujoco_seconds,
                                    camera_hz=30.0, seed=int(s), base_lead=args.base_lead,
                                    distance_m=float(d), **rest)
                       for s in args.mujoco_seeds for d in args.mujoco_distances]
            # the MuJoCo delta=0 reference is the harness's own baseline policy (aim at the
            # measurement, fire whenever the gate allows)
            mj_zero_runs = [run_scenario(spin, BaselinePolicy(), seconds=args.mujoco_seconds,
                                         camera_hz=30.0, seed=int(s), base_lead=args.base_lead,
                                         distance_m=float(d), **rest)
                            for s in args.mujoco_seeds for d in args.mujoco_distances]
            hits = [float(r["hit_rate"]) for r in mj_runs]
            mj_hit = float(np.mean(hits))
            mj_zero = float(np.mean([float(r["hit_rate"]) for r in mj_zero_runs]))
            mj_spread = float(max(hits) - min(hits)) if len(hits) > 1 else 0.0
        fmt = lambda v: "-" if v is None else f"{v:.3f}"
        gap = "-" if mj_hit is None else f"{t_hit['hit_rate'] - mj_hit:+.3f}"
        lines.append(f"| {name} | {t_hit['hit_rate']:.3f} | {t_zero:.3f} | "
                     f"{t_hit['hits_per_episode']:.2f} | {fmt(mj_hit)} | {fmt(mj_zero)} | {gap} |")
        data[name] = {"twin_hit": t_hit["hit_rate"], "twin_zero_delta": t_zero,
                      "twin_hits_per_episode": t_hit["hits_per_episode"],
                      "mujoco_hit": mj_hit, "mujoco_seeds": list(args.mujoco_seeds),
                      "mujoco_distances": list(args.mujoco_distances),
                      "mujoco_spread": mj_spread if mj_hit is not None else None}
    out = Path(args.out)
    out.write_text("\n".join(lines) + "\n", encoding="utf8")
    json_path = out.with_suffix(".json")
    json_path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf8")
    print("\n".join(lines[4:]))
    print(f"[table] wrote {out} and {json_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
