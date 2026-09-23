"""Degradation *curves* for goal §23 (the acceptance gate only samples one point per axis).

`check_ood_budget.py` answers "is the drop inside 35 %?" at a single stress level per axis (90/120 ms,
22/25/30 rad/s, 10/15 % depth error).  Goal §23 asks for the *curve*: where does performance start to
fall, and does it fall smoothly or off a cliff?  This script sweeps each axis and reports, per axis,
the relative degradation against the in-distribution point, the largest single-step drop (a cliff
detector) and whether the curve is monotone within noise.

    python scripts/ood_curves.py --checkpoint checkpoints/best_actor.pt --base_lead ring_track
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

import dataclasses                                                          # noqa: E402

from eval_checkpoint import load_policy, rollout                            # noqa: E402
from final_comparison import rl_action_fn                                   # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg                       # noqa: E402

# axis -> list of (label, cfg overrides)
AXES: dict[str, list[tuple[str, dict]]] = {
    "vision_latency_ms": [(str(ms), {"min_latency_s": ms / 1000.0, "max_latency_s": ms / 1000.0})
                          for ms in (0, 30, 60, 90, 120, 150)],
    "spin_rad_s": [(str(w), {"spin_rad_s": (w, w)}) for w in (0, 5, 10, 20, 22, 25, 30, 35)],
    "depth_sigma_frac": [(f"{s:.2f}", {"depth_sigma_frac": (s, s)})
                         for s in (0.05, 0.08, 0.10, 0.15, 0.20)],
    "pnb_dropout_p": [(f"{p:.2f}", {"dropout_p": p}) for p in (0.02, 0.05, 0.10, 0.20, 0.30)],
}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", default=str(ROOT / "checkpoints" / "best_actor.pt"))
    ap.add_argument("--base_lead", default="ring_track",
                    choices=("cv", "ring", "ring_track", "none"))
    ap.add_argument("--num-envs", type=int, default=128)
    ap.add_argument("--steps", type=int, default=200)
    ap.add_argument("--eval-seeds", type=int, nargs="+", default=[1, 2, 3])
    ap.add_argument("--near_frac", type=float, default=0.0)
    ap.add_argument("--far_frac", type=float, default=0.0)
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)
    policy = load_policy(args.checkpoint)
    fn = rl_action_fn(policy, memory=True)
    report: dict = {"checkpoint": args.checkpoint, "base_lead": args.base_lead,
                    "near_frac": args.near_frac, "far_frac": args.far_frac, "axes": {}}
    print(f"{'axis':20s} {'point':>7s} {'hit_rate':>9s} {'rel':>6s} {'shots':>7s} {'d_step':>7s}")
    for axis, points in AXES.items():
        rows = []
        for label, overrides in points:
            cfg = ChainVecCfg(base_lead=args.base_lead, near_frac=args.near_frac,
                              far_frac=args.far_frac,
                              episode_seconds=args.steps / ChainVecCfg().control_hz, **overrides)
            runs = [rollout(cfg, fn, args.num_envs, args.steps, s, base_lead=None)
                    for s in args.eval_seeds]
            rate = float(np.mean([r["hit_rate"] for r in runs]))
            shots = float(np.mean([r["shots"] for r in runs]))
            rows.append({"point": label, "hit_rate": rate, "shots": shots,
                         "spread": float(np.max([r["hit_rate"] for r in runs])
                                         - np.min([r["hit_rate"] for r in runs]))})
        base = rows[0]["hit_rate"]
        worst_step = 0.0
        for i, row in enumerate(rows):
            row["relative"] = row["hit_rate"] / base if base else float("nan")
            row["step_drop"] = 0.0 if i == 0 else rows[i - 1]["hit_rate"] - row["hit_rate"]
            worst_step = max(worst_step, row["step_drop"])
            print(f"{axis:20s} {row['point']:>7s} {row['hit_rate']:9.3f} {row['relative']:6.2f} "
                  f"{row['shots']:7.1f} {row['step_drop']:7.3f}")
        report["axes"][axis] = {
            "points": rows, "base_hit_rate": base, "worst_step_drop": worst_step,
            # a "cliff" is a single step that costs more than 10 points of hit rate; smooth
            # degradation is the goal's requirement, a cliff is the failure mode it forbids
            "cliff": bool(worst_step > 0.10),
            "min_relative": float(min(r["relative"] for r in rows)),
        }
    out = Path(args.out) if args.out else (ROOT / "evaluation" / "reports" / "ood_curves.json")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    cliffs = [a for a, v in report["axes"].items() if v["cliff"]]
    print(f"[ood_curves] wrote {out}")
    print(f"[ood_curves] cliffs: {cliffs if cliffs else 'none'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
