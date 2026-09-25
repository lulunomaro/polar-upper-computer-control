"""Where does a twin-vs-MuJoCo row actually come from?  One fixed distance at a time (goal §21).

The §22 table reports one number per row, so a row-level gap says nothing about *where* the two engines
disagree.  This probe pins the scenario (spin, base, gate, bullet model) and walks a distance grid,
reporting the twin, the harness and their gap at each point -- the distance breakdown the section 21
difference report asks for, and the measurement that says whether a gap is one regime or the whole row.

    python scripts/probe_engine_gap_by_distance.py --spin 0
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from policies.networks import NetworkCfg, RecurrentActorCritic                    # noqa: E402
from sim2sim_acceptance_table import twin_run, twin_zero                         # noqa: E402
from simsim_mujoco.sim2sim_eval import BaselinePolicy, OnnxPolicy, run_scenario  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", default=str(ROOT / "checkpoints" / "best_actor.pt"))
    ap.add_argument("--onnx", default=str(ROOT / "exports" / "actor.onnx"))
    ap.add_argument("--spin", type=float, default=0.0)
    ap.add_argument("--distances", type=float, nargs="+", default=[0.655, 1.755, 4.703, 9.612],
                    help="default: the delivered arm's bucket-mix quantiles (scripts/"
                         "sim2sim_acceptance_table.py::distance_mix)")
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2, 3, 4, 5])
    ap.add_argument("--steps", type=int, default=200)
    ap.add_argument("--num-envs", type=int, default=128)
    ap.add_argument("--out", default=str(ROOT / "evaluation" / "reports"
                                         / "engine_gap_by_distance.json"))
    args = ap.parse_args(argv)

    payload = torch.load(args.checkpoint, map_location="cpu", weights_only=False)
    policy = RecurrentActorCritic(NetworkCfg(**payload["network"]))
    policy.load_state_dict(payload["policy"])
    policy.eval()

    twin_run.base_lead = twin_zero.base_lead = "ring_track"
    twin_run.near_frac = twin_run.far_frac = 0.0
    twin_zero.near_frac = twin_zero.far_frac = 0.0

    print(f"{'distance':>9} {'twin':>7} {'twin d=0':>9} {'mujoco':>7} {'mj d=0':>7} {'gap':>7}")
    rows = {}
    for distance in args.distances:
        cfg_kwargs = {"spin_rad_s": (args.spin, args.spin), "distance_m": (distance, distance)}
        twin = twin_run(policy, cfg_kwargs, steps=args.steps, num_envs=args.num_envs)
        twin0 = twin_zero(policy, cfg_kwargs, steps=args.steps, num_envs=args.num_envs)
        runs = [run_scenario(args.spin, OnnxPolicy(args.onnx), seconds=args.seconds, seed=int(seed),
                             base_lead="ring_track", distance_m=float(distance))
                for seed in args.seeds]
        zeros = [run_scenario(args.spin, BaselinePolicy(), seconds=args.seconds, seed=int(seed),
                              base_lead="ring_track", distance_m=float(distance))
                 for seed in args.seeds]
        mujoco = float(np.mean([float(run["hit_rate"]) for run in runs]))
        mujoco0 = float(np.mean([float(run["hit_rate"]) for run in zeros]))
        per_seed = [float(run["hit_rate"]) for run in runs]
        rows[f"{distance:g}"] = {"twin_hit": float(twin["hit_rate"]),
                                 "twin_zero_delta": float(twin0),
                                 "twin_hits_per_episode": float(twin["hits_per_episode"]),
                                 "mujoco_hit": mujoco, "mujoco_zero_delta": mujoco0,
                                 "mujoco_seeds": [int(s) for s in args.seeds],
                                 "mujoco_per_seed": per_seed,
                                 "gap": float(twin["hit_rate"]) - mujoco}
        print(f"{distance:9.3f} {twin['hit_rate']:7.3f} {twin0:9.3f} {mujoco:7.3f} {mujoco0:7.3f} "
              f"{float(twin['hit_rate']) - mujoco:+7.3f}")

    payload_out = {"spin_rad_s": args.spin, "seconds": args.seconds,
                   "base_lead": "ring_track", "checkpoint": args.checkpoint, "onnx": args.onnx,
                   "steps": args.steps, "num_envs": args.num_envs, "rows": rows}
    out = Path(args.out)
    out.write_text(json.dumps(payload_out, indent=2) + "\n", encoding="utf8")
    print(f"[gap] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
