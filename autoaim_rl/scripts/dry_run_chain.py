"""CLI for the end-to-end dry run (goal §39 TASK 13).

    python scripts/dry_run_chain.py --spin 6 --duration 3 --out evaluation/reports/dry_run.json

Writes the metrics JSON that later phases (Isaac, MuJoCo, real robot) will be compared against.
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from evaluation.dry_run import DryRunConfig, run            # noqa: E402
from perception.virtual_pnp import VirtualPnPConfig         # noqa: E402

CLEAN = VirtualPnPConfig(depth_sigma_frac=(0.0, 0.0), lateral_sigma_px=(0.0, 0.0),
                         yaw_sigma_deg=(0.0, 0.0), depth_bias_frac=(0.0, 0.0),
                         xyz_bias_m=(0.0, 0.0), yaw_bias_deg=(0.0, 0.0), latency_s=(0.0, 0.0),
                         jitter_s=0.0, dropout_p=0.0, outlier_p=0.0)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Simulator -> VirtualPnP -> Observation -> dummy "
                                             "policy -> Ballistic -> PID -> Gimbal")
    ap.add_argument("--duration", type=float, default=3.0)
    ap.add_argument("--spin", type=float, default=6.0, help="target spin [rad/s]")
    ap.add_argument("--distance", type=float, default=5.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--clean", action="store_true", help="ideal sensor (no noise/latency)")
    ap.add_argument("--out", default=str(ROOT / "evaluation" / "reports" / "dry_run.json"))
    args = ap.parse_args(argv)
    cfg = DryRunConfig(duration_s=args.duration, spin_rad_s=args.spin, distance_m=args.distance,
                       seed=args.seed, pnp=CLEAN if args.clean else VirtualPnPConfig())
    result = run(cfg)
    result["config"] = {k: v for k, v in asdict(cfg).items() if k != "pnp"}
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf8")
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
