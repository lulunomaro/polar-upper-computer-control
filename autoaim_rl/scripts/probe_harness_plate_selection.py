"""Which plate does the MuJoCo harness actually measure?  (measured, not assumed)

``sim2sim_eval.run_scenario`` takes the highest-confidence detection the shared ``VirtualPnPSensor``
returns.  That sensor emits *every* in-frame plate within range, and its confidence is
``clip(1 - range/12, ...)`` scaled by a noise factor -- but the four plates of a ring sit at almost the
same range from the muzzle, so the ranking is decided by that noise term and the choice is close to
arbitrary.  The twin and the robot-side adaptor instead use the camera model's own rule
(``common.measurement_model``: most face-on plate, ``facing > 0.3``, inside 12 m), which is the plate a
detector can actually see.

This probe measures how often the harness's choice agrees with that rule, and how often it measures a
plate the camera model would call invisible.

    python scripts/probe_harness_plate_selection.py
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from common.measurement_model import FACING_COS_THRESHOLD, MAX_PLATE_RANGE_M   # noqa: E402
from gimbal_lab.assets.gimbal_asset import ChainTargetRing                    # noqa: E402
from perception.virtual_pnp import CameraIntrinsics, VirtualPnPConfig, VirtualPnPSensor  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--spins", type=float, nargs="+", default=[0.0, 10.0, 20.0])
    ap.add_argument("--seconds", type=float, default=2.0)
    ap.add_argument("--distance", type=float, default=5.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--camera_hz", type=float, default=30.0)
    args = ap.parse_args(argv)

    dt = 0.01
    print(f"{'spin':>5} {'frames':>7} {'agree':>7} {'invisible':>10} {'chosen facing':>14} "
          f"{'best facing':>12}")
    for spin in args.spins:
        ring = ChainTargetRing(distance_m=args.distance, spin_rad_s=spin)
        sensor = VirtualPnPSensor(camera=CameraIntrinsics(), seed=args.seed,
                                  config=VirtualPnPConfig(latency_s=(0.0, 0.0)))
        muzzle = np.array([0.0, 0.0, ring.height])
        chosen, best_seen = [], []
        agree = invisible = frames = 0
        for k in range(int(round(args.seconds / dt))):
            t = (k + 1) * dt
            plates, normals = ring.state(t)
            dets = sensor.step(t, plates, [math.atan2(n[1], n[0]) for n in normals],
                               0.0, 0.0, muzzle_world=muzzle)
            if not dets:
                continue
            picked = max(dets, key=lambda d: d.confidence)
            rel = plates - muzzle
            span = np.linalg.norm(rel, axis=1)
            facing = (normals * (-rel / span[:, None])).sum(-1)
            index = int(picked.armor_id)
            frames += 1
            chosen.append(float(facing[index]))
            best_seen.append(float(facing.max()))
            if index == int(np.argmax(facing)):
                agree += 1
            if facing[index] <= FACING_COS_THRESHOLD or span[index] > MAX_PLATE_RANGE_M:
                invisible += 1
        if not frames:
            print(f"{spin:5.1f} {0:7d}  (no frames)")
            continue
        print(f"{spin:5.1f} {frames:7d} {agree / frames:6.1%} {invisible / frames:9.1%} "
              f"{np.median(chosen):7.2f} [{min(chosen):+.2f},{max(chosen):+.2f}] "
              f"{np.median(best_seen):7.2f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
