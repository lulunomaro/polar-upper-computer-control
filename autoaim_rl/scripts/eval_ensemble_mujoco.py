"""The ensemble has to be validated in the independent engine too (goal §20-§22).

`eval_ensemble.py` measures the ensemble in the twin; this runs the same combination rule (mean of the
members' corrections, majority of their fire logits, one hidden state per member) through the MuJoCo
harness, which is the engine the goal treats as the independent check.  It shares nothing with the twin
except the observation spec, the policy files and the scenario definition.

    python scripts/eval_ensemble_mujoco.py --onnx exports/actor_v47_warmfire_s5.onnx \
        exports/actor_v46_warmfire_s7.onnx exports/actor_v46_warmfire_s11.onnx \
        exports/actor_v47_warmfire_s3.onnx --base_lead ring_track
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

from deployment.regime_selector import RegimeSelectingPolicy              # noqa: E402
from simsim_mujoco.sim2sim_eval import OnnxPolicy, run_scenario          # noqa: E402


class EnsembleOnnxPolicy:
    """Members' corrections averaged, trigger by majority -- the rule the bridge implements."""

    def __init__(self, paths) -> None:
        self.members = [OnnxPolicy(p) for p in paths]
        self.logits: list[float] = []

    def reset(self) -> None:
        for member in self.members:
            member.reset()

    @property
    def max_correction(self) -> float:
        return self.members[0].max_correction

    def __call__(self, obs, valid):
        deltas, votes = [], []
        for member in self.members:
            delta, fire = member(obs, valid)
            deltas.append(np.asarray(delta, dtype=float))
            votes.append(1.0 if fire else 0.0)
        mean = np.mean(deltas, axis=0)
        fraction = float(np.mean(votes))
        self.logits.append(fraction)
        return mean, bool(fraction > 0.5 and valid)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--onnx", nargs="+", required=True)
    ap.add_argument("--base_lead", default="ring_track", choices=("cv", "ring", "ring_track"))
    ap.add_argument("--spins", type=float, nargs="+", default=[0.0, 10.0, 20.0])
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
    ap.add_argument("--select-omega", type=float, default=None,
                    help="route between the first two members by the measured spin rate (rad/s) instead "
                         "of averaging them: below the threshold the first member, above it the second")
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)
    report: dict = {"onnx": args.onnx, "base_lead": args.base_lead, "rows": {}}
    print(f"{'scenario':12s} {'ensemble':>10s} {'spread':>8s} " +
          " ".join(f"{Path(p).stem[-12:]:>14s}" for p in args.onnx))
    for spin in args.spins:
        ens_rates, member_rates = [], [[] for _ in args.onnx]
        for seed in args.seeds:
            if args.select_omega is not None:
                if len(args.onnx) != 2:
                    raise SystemExit("--select-omega takes exactly two ONNX files (slow, fast)")
                policy = RegimeSelectingPolicy(OnnxPolicy(args.onnx[0]), OnnxPolicy(args.onnx[1]),
                                               slow_below_rad_s=args.select_omega)
            else:
                policy = EnsembleOnnxPolicy(args.onnx)
            run = run_scenario(spin, policy, seconds=args.seconds, camera_hz=30.0, seed=seed,
                               base_lead=args.base_lead)
            ens_rates.append(run["hit_rate"])
            for i, path in enumerate(args.onnx):
                single = run_scenario(spin, OnnxPolicy(path), seconds=args.seconds, camera_hz=30.0,
                                      seed=seed, base_lead=args.base_lead)
                member_rates[i].append(single["hit_rate"])
        row = {"ensemble": float(np.mean(ens_rates)),
               "ensemble_spread": float(max(ens_rates) - min(ens_rates)),
               "members": [float(np.mean(rates)) for rates in member_rates]}
        report["rows"][f"spin_{spin:g}_rad_s"] = row
        print(f"{f'spin_{spin:g}':12s} {row['ensemble']:10.3f} {row['ensemble_spread']:8.3f} " +
              " ".join(f"{m:14.3f}" for m in row["members"]))
    # A member that is dead in this engine must not be in the ensemble: the twin score cannot see that
    # (v46_warmfire_s11 fires 38-44 shots here and hits none while reading 25.18 hits/episode in the
    # twin; v47_warmfire_s3 never opens the gate at all).  Screen explicitly.
    screens = {}
    for i, path in enumerate(args.onnx):
        rates = [report["rows"][k]["members"][i] for k in report["rows"]]
        screens[Path(path).stem] = {"hit_rates": rates, "keep": bool(max(rates) > 0.05)}
    report["screen"] = screens
    print("[ensemble-mujoco] member screen (keep a member only if it hits in *this* engine):")
    for name, row in screens.items():
        print(f"      {name:34s} {'KEEP' if row['keep'] else 'DROP':5s} max={max(row['hit_rates']):.3f}")
    out = Path(args.out) if args.out else (ROOT / "evaluation" / "reports"
                                           / "eval_ensemble_mujoco.json")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    print(f"[ensemble-mujoco] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
