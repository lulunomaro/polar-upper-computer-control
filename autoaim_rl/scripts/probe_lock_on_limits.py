"""How good is the B1 spin-rate channel, and where does it break? (measured, not assumed)

Two questions the B1 acceptance table needs answered with numbers.

1. **Accuracy against a constant spin.**  The published feasibility numbers (11-33 % error,
   ``B1_FEASIBILITY_20260924.md``) are confounded: ``ChainVecCfg.spin_flip_per_s`` defaults to
   0.15/s, so about 45 % of four-second episodes reverse, and a reversed environment's final
   estimate is *supposed* to be the opposite sign.  Scoring it against ``+spin`` measures the
   reversal, not the estimator.
2. **Whether the association survives a reversal at all.**  The greedy nearest-candidate rule
   predicts the next phase from the running rate.  After a reversal the true step is ``-a`` per frame
   (``a = spin * dt``) while the aliased branch -- one armour spacing per frame -- sits at
   ``spacing - a``.  The alias is closer whenever ``a > spacing / 4``, i.e. above
   ``spacing / (4 * dt)`` = 11.78 rad/s at 30 Hz, and the estimate then locks to ``spacing / dt - spin``.

    python scripts/probe_lock_on_limits.py

Writes ``evaluation/reports/lock_on_limits.json``.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from common.estimators import LockOnRateEstimator              # noqa: E402
from probe_identity_rate import associate_continuity, collect  # noqa: E402

SPACING = math.pi / 2.0
CAMERA_HZ = 30.0


def constant_spin_rows(spins, steps, envs, seed):
    """p50 absolute error of each estimator on a *reversal-free* twin stream."""

    rows = {}
    for spin in spins:
        yaw_s, _, _, t_s = collect(spin, steps, envs, seed, flip_per_s=0.0)
        production, batch = [], []
        for t, yaw in zip(t_s, yaw_s):
            if len(t) < 4:
                continue
            estimator = LockOnRateEstimator()
            for tt, yy in zip(t, yaw):
                estimator.update(tt, yy)
            production.append(estimator.rate)
            batch.append(associate_continuity(t, yaw))
        production = np.array(production)
        batch = np.array(batch)
        rows[f"{spin:g}"] = {
            "n": int(production.size),
            "production_abs_err_p50": float(np.median(np.abs(production - spin))),
            "production_median": float(np.median(production)),
            "batch_abs_err_p50": float(np.median(np.abs(batch - spin))),
            "batch_median": float(np.median(batch)),
        }
    return rows


def reversal_rows(spins, seconds=6.0, flip_at=2.0, camera_hz=CAMERA_HZ):
    """Where the association breaks: recovery after a reversal, against the predicted alias."""

    rows = {}
    dt = 1.0 / camera_hz
    for spin in spins:
        estimator = LockOnRateEstimator()
        phase = 0.0
        after = []
        for i in range(int(seconds * camera_hz)):
            t = (i + 1) * dt
            phase += (spin if t < flip_at else -spin) * dt
            estimator.update(t, phase)
            if t > flip_at:
                after.append((t, estimator.rate))
        recovered = any(abs(value + spin) <= 0.1 * spin for _, value in after)
        alias = SPACING / dt - spin
        rows[f"{spin:g}"] = {
            "step_per_frame_rad": spin * dt,
            "recovered": bool(recovered),
            "final_estimate": float(after[-1][1]),
            "predicted_alias": float(alias),
        }
    return rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--spins", type=float, nargs="+", default=[0.0, 5.0, 10.0, 20.0])
    ap.add_argument("--reversal-spins", type=float, nargs="+",
                    default=[5.0, 8.0, 10.0, 11.0, 12.0, 13.0, 15.0, 20.0])
    ap.add_argument("--steps", type=int, default=400)
    ap.add_argument("--envs", type=int, default=64)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", default=str(ROOT / "evaluation" / "reports" / "lock_on_limits.json"))
    args = ap.parse_args(argv)
    report = {
        "camera_hz": CAMERA_HZ,
        "spacing_rad": SPACING,
        "reversal_alias_threshold_rad_s": SPACING / (4.0 / CAMERA_HZ),
        "constant_spin_flip_off": constant_spin_rows(args.spins, args.steps, args.envs, args.seed),
        "reversal": reversal_rows(args.reversal_spins),
    }
    print(f"{'spin':>5} {'n':>4} {'prod p50|err|':>14} {'prod median':>12} "
          f"{'batch p50|err|':>15} {'batch median':>13}")
    for spin, row in report["constant_spin_flip_off"].items():
        print(f"{spin:>5} {row['n']:4d} {row['production_abs_err_p50']:14.3f} "
              f"{row['production_median']:12.3f} {row['batch_abs_err_p50']:15.3f} "
              f"{row['batch_median']:13.3f}")
    print()
    print(f"reversal alias threshold = spacing/(4*dt) = "
          f"{report['reversal_alias_threshold_rad_s']:.2f} rad/s")
    print(f"{'spin':>5} {'step/frame':>11} {'recovered':>10} {'final':>9} {'alias':>9}")
    for spin, row in report["reversal"].items():
        print(f"{spin:>5} {row['step_per_frame_rad']:11.3f} "
              f"{('yes' if row['recovered'] else 'NO'):>10} {row['final_estimate']:9.3f} "
              f"{row['predicted_alias']:9.3f}")
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    print(f"[probe] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
