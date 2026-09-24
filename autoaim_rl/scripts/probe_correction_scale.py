"""Is the action head over-correcting in the regimes where it is a liability? (goal section 14/19)

The delivered policy loses to its own Delta=0 reference on the far-static row (-1.05 hits/episode) and on
every translation row, while it wins on the spin rows.  A previous probe found the head is regime-blind:
mean |delta| is 0.159 on a stationary target and 0.158 at 10 rad/s, i.e. it applies the same size of
correction whether or not a correction is warranted.  If that is the mechanism, then scaling the
correction down should recover the weak rows and cost the spin rows -- which is a directly actionable
finding for the reward price (correction_penalty) instead of a curriculum guess.

    python scripts/probe_correction_scale.py
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from eval_checkpoint import load_policy, rollout                       # noqa: E402
from final_comparison import rl_action_fn                             # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg                 # noqa: E402

SCALES = (0.0, 0.25, 0.5, 0.75, 1.0)
# (label, cfg kwargs): the two rows the head loses, plus the rows it wins, as controls
ROWS = [
    ("far static 8 m", dict(spin_rad_s=(0.0, 0.0), distance_m=(8.0, 8.0))),
    ("near static 3 m", dict(spin_rad_s=(0.0, 0.0), distance_m=(3.0, 3.0))),
    ("translation 1 m/s", dict(spin_rad_s=(0.0, 0.0), target_motion="cv",
                               target_speed_mps=(1.0, 1.0), target_heading_band_deg=0.0)),
    ("spin 10 rad/s", dict(spin_rad_s=(10.0, 10.0))),
]


def scaled(fn, k: float):
    def wrapped(env):
        action = np.array(fn(env), dtype=np.float32)
        action[:, :3] *= k
        return action

    return wrapped


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", default=str(ROOT / "checkpoints" / "best_actor.pt"))
    ap.add_argument("--num-envs", type=int, default=128)
    ap.add_argument("--steps", type=int, default=200)
    ap.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3])
    ap.add_argument("--out", default=str(ROOT / "evaluation" / "reports"
                                         / "correction_scale_probe.json"))
    args = ap.parse_args(argv)
    policy = load_policy(args.checkpoint)
    base_fn = rl_action_fn(policy, memory=True)
    report = {"checkpoint": args.checkpoint, "scales": list(SCALES), "rows": {}}
    print(f"{'row':>18} " + " ".join(f"k={k:<5.2f}" for k in SCALES) + "   best k")
    for label, kwargs in ROWS:
        cfg = ChainVecCfg(base_lead="ring_track", episode_seconds=args.steps / 100.0,
                          far_frac=0.25, **kwargs)
        hits = {}
        for k in SCALES:
            runs = [rollout(cfg, scaled(base_fn, k), args.num_envs, args.steps, s)
                    for s in args.seeds]
            hits[k] = float(np.mean([r["hits"] for r in runs]))
        best = max(hits, key=lambda k: hits[k])
        report["rows"][label] = {"hits_per_episode": {str(k): v for k, v in hits.items()},
                                 "best_scale": best}
        print(f"{label:>18} " + " ".join(f"{hits[k]:7.2f}" for k in SCALES) + f"   {best}")
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    print(f"[probe] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())