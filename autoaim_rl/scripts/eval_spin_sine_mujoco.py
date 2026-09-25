"""The sinusoidal four-plate scenario in the **independent** engine (user request, 2026-09-24).

``scripts/eval_spin_sine.py`` measures this motion on the twin.  The goal (§20-§22) is not "the twin
likes it" but ``Isaac ~ MuJoCo ~ real``, so this script replays the *same* seven rows through
``simsim_mujoco/sim2sim_eval.py``: MuJoCo physics, the shared virtual PnP sensor, the shared
observation builder, the shared ballistic solver and the shared PID, with only the frozen ONNX actor
in the loop.  Each row also runs its own ``Delta=0`` reference (its analytic base: aim straight at
the measurement, fire whenever the target is visible), so "did the learned correction help" has a
number in this engine too.

    python scripts/eval_spin_sine_mujoco.py --onnx exports/actor.onnx --seeds 1 2 3 --seconds 6
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np

THIS = Path(__file__).resolve()
ROOT = THIS.parents[1]
for path in (ROOT, ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from simsim_mujoco.sim2sim_eval import (  # noqa: E402
    BaselinePolicy, OnnxPolicy, aggregate, run_scenario)

# (label, base spin, amplitude, frequency) -- identical to scripts/eval_spin_sine.py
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
    ap.add_argument("--onnx", default=str(ROOT / "exports" / "actor.onnx"))
    ap.add_argument("--base-lead", default="ring_track",
                    choices=("cv", "ring", "ring_track", "none"))
    ap.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3])
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--dt", type=float, default=0.01)
    ap.add_argument("--camera-hz", type=float, default=30.0)
    ap.add_argument("--latency-ms", type=float, default=None)
    ap.add_argument("--distances", type=float, nargs="+", default=[5.0],
                    help="distances the row is averaged over.  The twin's sine table samples its training "
                         "range mix, so a single 5 m column would be a different question (see "
                         "ENGINE_DIFFERENCE_20260925.md); the delivered arm's mix quantiles are "
                         "0.655 1.755 4.703 9.612")
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)

    policy = OnnxPolicy(args.onnx)
    reference = BaselinePolicy()
    report = {"engine": "mujoco", "onnx": args.onnx, "base_lead": args.base_lead,
              "seeds": list(args.seeds), "seconds": args.seconds, "dt": args.dt,
              "camera_hz": args.camera_hz, "latency_ms": args.latency_ms,
              "distances": list(args.distances), "rows": {}}
    print(f"{'scenario':34s} {'shots':>6s} {'hits':>6s} {'hit rate':>9s} {'spread':>7s} "
          f"{'Delta=0 rate':>12s} {'aim err':>8s}")
    for label, base_spin, amp, hz in ROWS:
        kwargs = dict(base_lead=args.base_lead, spin_sine_amp_rad_s=amp, spin_sine_hz=hz,
                      camera_hz=args.camera_hz, latency_ms=args.latency_ms, dt=args.dt)
        policy.reset()
        runs = [run_scenario(base_spin, policy, seconds=args.seconds, seed=seed,
                             distance_m=float(distance), **kwargs)
                for seed in args.seeds for distance in args.distances]
        ref_runs = [run_scenario(base_spin, reference, seconds=args.seconds, seed=seed,
                                 distance_m=float(distance), **kwargs)
                    for seed in args.seeds for distance in args.distances]
        row = aggregate(runs)
        ref = aggregate(ref_runs)
        row["reference_delta0_rate"] = ref["hit_rate"]
        row["reference_delta0_hits"] = ref["hits"]
        row["head_rate"] = row["hit_rate"] - ref["hit_rate"]
        report["rows"][label] = row
        print(f"{label:34s} {row['shots']:6d} {row['hits']:6d} {row['hit_rate']:9.3f} "
              f"{row['hit_rate_spread']:7.3f} {ref['hit_rate']:12.3f} "
              f"{row['mean_aim_error_deg']:7.2f}deg")
    out = Path(args.out) if args.out else (
        ROOT / "evaluation" / "reports" / "spin_sine_mujoco.json")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    print(f"[spin-sine-mujoco] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())