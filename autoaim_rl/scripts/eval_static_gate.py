"""Would a "static-target" gate help?  The head costs hits where the analytic base is already right.

Every arm in this workstream loses to its own Δ≡0 reference on the *stationary* target (the delivered
artefact 8.33 vs 10.44 hits/episode; the best candidate 9.70 vs 10.45) and beats it from 5 rad/s up.
That suggests a hybrid: use the base where the target is not moving and the learned correction only
where it has something to correct.

This script measures the upper bound of that idea: it zeroes the policy's hit-point correction for
environments whose *simulator* spin is below a threshold, which a deployment cannot read directly --
the deployment-side version has to estimate ω from consecutive PnP frames (the bridge already fits a
smoothed ω for its ring_track lead).  Use the numbers here to decide whether the estimate is worth
building, and note that the gate is applied to the *aim* only: the learned trigger keeps running.

    python scripts/eval_static_gate.py --checkpoint checkpoints/best_actor.pt --base_lead ring_track
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from compare_baselines import _straight                                            # noqa: E402
from eval_checkpoint import load_policy, rollout                                   # noqa: E402
from final_comparison import rl_action_fn                                          # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg                              # noqa: E402


def gated_action_fn(policy, gate_omega: float):
    """The learned correction only above ``gate_omega`` rad/s; the trigger is untouched."""

    inner = rl_action_fn(policy, memory=True)

    def fn(env):
        action = np.asarray(inner(env), dtype=np.float32).copy()
        spin = env.spin.detach().cpu().numpy()
        static = np.abs(spin) < float(gate_omega)
        action[static, :3] = 0.0
        return action

    return fn


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", default=str(ROOT / "checkpoints" / "best_actor.pt"))
    ap.add_argument("--base_lead", default="ring_track",
                    choices=("cv", "ring", "ring_track", "none"))
    ap.add_argument("--spins", type=float, nargs="+", default=[0.0, 5.0, 10.0, 15.0, 20.0])
    ap.add_argument("--gates", type=float, nargs="+", default=[0.5, 1.0, 2.0])
    ap.add_argument("--num-envs", type=int, default=128)
    ap.add_argument("--steps", type=int, default=200)
    ap.add_argument("--eval-seeds", type=int, nargs="+", default=[1, 2, 3])
    ap.add_argument("--near_frac", type=float, default=0.0)
    ap.add_argument("--far_frac", type=float, default=0.0)
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)
    policy = load_policy(args.checkpoint)
    plain = rl_action_fn(policy, memory=True)
    report: dict = {"checkpoint": args.checkpoint, "base_lead": args.base_lead, "rows": {}}
    header = f"{'scenario':14s} {'policy':>8s} {'delta0':>8s}" + "".join(
        f"{'gate' + str(g):>10s}" for g in args.gates)
    print(header)
    totals = {name: 0.0 for name in ["policy", "delta0"] + [f"gate{g}" for g in args.gates]}
    for spin in args.spins:
        cfg = ChainVecCfg(spin_rad_s=(spin, spin), episode_seconds=args.steps / ChainVecCfg().control_hz,
                          base_lead=args.base_lead, near_frac=args.near_frac, far_frac=args.far_frac)
        row: dict = {}
        runs = [rollout(cfg, plain, args.num_envs, args.steps, s, base_lead=None)
                for s in args.eval_seeds]
        row["policy"] = float(np.mean([r["hits"] for r in runs]))
        zero = [rollout(cfg, _straight, args.num_envs, args.steps, s, base_lead=None)
                for s in args.eval_seeds]
        row["delta0"] = float(np.mean([r["hits"] for r in zero]))
        for gate in args.gates:
            runs = [rollout(cfg, gated_action_fn(policy, gate), args.num_envs, args.steps, s,
                            base_lead=None) for s in args.eval_seeds]
            row[f"gate{gate}"] = float(np.mean([r["hits"] for r in runs]))
        report["rows"][f"spin_{spin:g}"] = row
        for key, value in row.items():
            totals[key] += value
        print(f"{f'spin_{spin:g}':14s} {row['policy']:8.2f} {row['delta0']:8.2f}" + "".join(
            f"{row[f'gate{g}']:10.2f}" for g in args.gates))
    report["totals"] = totals
    print(f"{'TOTAL':14s} {totals['policy']:8.2f} {totals['delta0']:8.2f}" + "".join(
        f"{totals[f'gate{g}']:10.2f}" for g in args.gates))
    out = Path(args.out) if args.out else (ROOT / "evaluation" / "reports" / "static_gate.json")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    print(f"[static_gate] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
