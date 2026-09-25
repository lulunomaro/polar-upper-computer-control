"""Hit rate against a **sinusoidally spinning** four-plate target (user request, 2026-09-24).

`ChainVecCfg.spin_sine_amp_rad_s` / `spin_sine_hz` make the ring's rate follow
`omega(t) = spin_rad_s + amp * sin(2*pi*f*t)`, allowed to go negative so the ring really reverses (the
effective rate is `spin * spin_dir`).  With four plates and a large amplitude that is the hardest of the
goal's target motions: a continuously changing rate, two reversals per period, and plate associations
that change whenever the ring passes a plate.

Each row is the strict protocol (3 eval seeds x 128 envs x 200 steps, GRU hidden threaded) and reports the
policy next to its own analytic base (E: env lead, delta = 0, always firing) and Baseline B (the ring
model), so "did the policy beat what it was given" has a number.

    python scripts/eval_spin_sine.py --checkpoint checkpoints/best_actor.pt --base-lead ring_track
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

from compare_baselines import _ring_model, _straight                  # noqa: E402
from eval_checkpoint import load_policy, rollout                      # noqa: E402
from final_comparison import rl_action_fn                             # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg                 # noqa: E402

# (label, base spin, amplitude, frequency)
ROWS = [
    ("sine 0 +-5 rad/s, 1 Hz", 0.0, 5.0, 1.0),
    ("sine 0 +-10 rad/s, 1 Hz", 0.0, 10.0, 1.0),
    ("sine 0 +-20 rad/s, 1 Hz", 0.0, 20.0, 1.0),
    ("sine 10 +-10 rad/s, 0.5 Hz", 10.0, 10.0, 0.5),
    ("sine 10 +-10 rad/s, 1 Hz", 10.0, 10.0, 1.0),
    ("sine 10 +-10 rad/s, 2 Hz", 10.0, 10.0, 2.0),
    ("sine 15 +-15 rad/s, 1 Hz (reverses)", 15.0, 15.0, 1.0),
]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", default=str(ROOT / "checkpoints" / "best_actor.pt"))
    ap.add_argument("--base-lead", default="ring_track", choices=("cv", "ring", "ring_track", "none"))
    ap.add_argument("--num-envs", type=int, default=128)
    ap.add_argument("--steps", type=int, default=200)
    ap.add_argument("--eval-seeds", type=int, nargs="+", default=[1, 2, 3])
    ap.add_argument("--near_frac", type=float, default=0.0,
                    help="distance-bucket fraction the policy was trained with; the independent engine's "
                         "sine table is scored over the same mix, so a default-only twin column would be "
                         "a different question (see ENGINE_DIFFERENCE_20260925.md)")
    ap.add_argument("--far_frac", type=float, default=0.0)
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)
    policy = load_policy(args.checkpoint)
    fn = rl_action_fn(policy, memory=True)
    report = {"checkpoint": args.checkpoint, "base_lead": args.base_lead,
              "near_frac": args.near_frac, "far_frac": args.far_frac, "rows": {}}
    print(f"{'scenario':34s} {'policy hits/ep':>14s} {'hit rate':>9s} {'E hits/ep':>10s} "
          f"{'B hits/ep':>10s} {'head':>7s}")
    for label, base_spin, amp, hz in ROWS:
        cfg_kwargs = dict(spin_rad_s=(base_spin, base_spin), spin_sine_amp_rad_s=amp,
                          spin_sine_hz=hz, base_lead=args.base_lead,
                          near_frac=args.near_frac, far_frac=args.far_frac,
                          episode_seconds=args.steps / ChainVecCfg().control_hz)
        runs = [rollout(ChainVecCfg(**cfg_kwargs), fn, args.num_envs, args.steps, s)
                for s in args.eval_seeds]
        env_runs = [rollout(ChainVecCfg(**cfg_kwargs), _straight, args.num_envs, args.steps, s,
                            base_lead=None) for s in args.eval_seeds]
        b_runs = [rollout(ChainVecCfg(**cfg_kwargs), _ring_model, args.num_envs, args.steps, s,
                          base_lead=False) for s in args.eval_seeds]
        hits = float(np.mean([r["hits"] for r in runs]))
        env_hits = float(np.mean([r["hits"] for r in env_runs]))
        b_hits = float(np.mean([r["hits"] for r in b_runs]))
        row = {"policy_hits": hits, "policy_hit_rate": float(np.mean([r["hit_rate"] for r in runs])),
               "policy_spread": float(np.max([r["hits"] for r in runs])
                                      - np.min([r["hits"] for r in runs])),
               "env_hits": env_hits, "baseline_b_hits": b_hits, "head": hits - env_hits}
        report["rows"][label] = row
        print(f"{label:34s} {hits:14.2f} {row['policy_hit_rate']:9.3f} {env_hits:10.2f} "
              f"{b_hits:10.2f} {row['head']:+7.2f}")
    out = Path(args.out) if args.out else (ROOT / "evaluation" / "reports" / "spin_sine.json")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    print(f"[spin-sine] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
