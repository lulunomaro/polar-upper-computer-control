"""How much of the twin-vs-evaluator difference is the two projectile integrators? (goal §15)

The training twin flies the bullet with semi-implicit Euler at the control step (``pos += vel * dt``,
``vel_z -= g * dt``, ``gimbal_lab/envs/chain_vec_env.py``) and scores a swept segment against the plate
each step; the evaluation flies Runge-Kutta 4 at a 20 us step (``evaluation/projectile.py``).  Goal §15
wants the two implementations independent, so the question is not "which is right" but "how big is the
difference they put into every hit-rate comparison".

This probe sweeps the vertical aim through the plate at the delivered arm's bucket-mix distances and
reports, for the same launch state, three hit envelopes: RK4 at 20 us, Euler at the twin's control step
(10 ms) and Euler at 20 us.  The first two differ by scheme *and* step; the last two differ only by step.

    python scripts/probe_projectile_engines.py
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

from ballistic.solver import BallisticSolver             # noqa: E402
from evaluation.projectile import simulate_shot          # noqa: E402
from gimbal_lab.assets.gimbal_asset import ChainTargetRing  # noqa: E402

GRAVITY = 9.81
MUZZLE = np.array([0.0, 0.0, 0.35])
SPEED = 25.0
PLATE_ON = np.array([1.0, 0.0, 0.0])          # the near plate's outward normal points back at the muzzle


def euler_hit(plate, pitch: float, dt: float) -> bool:
    """The twin's own integrator and swept test, verbatim (chain_vec_env lines 1267-1269, 1042-1068)."""

    pos = MUZZLE.copy()
    vel = SPEED * np.array([math.cos(pitch), 0.0, math.sin(pitch)])
    radius = 0.0085
    for _ in range(int(round(3.0 / dt))):
        prev = pos.copy()
        pos = pos + vel * dt
        vel = vel.copy()
        vel[2] = vel[2] - GRAVITY * dt
        segment = pos - prev
        denom = float(segment @ PLATE_ON)
        if abs(denom) < 1e-12:
            continue
        tpar = float((plate - prev) @ PLATE_ON) / denom
        if not 0.0 <= tpar <= 1.0:
            continue
        crossing = prev + tpar * segment
        rel = crossing - plate
        in_plane = rel - float(rel @ PLATE_ON) * PLATE_ON
        tangent = np.cross([0.0, 0.0, 1.0], PLATE_ON)
        tangent = tangent / np.linalg.norm(tangent)
        if abs(float(in_plane @ tangent)) <= 0.135 / 2 + radius and \
                abs(float(in_plane @ [0.0, 0.0, 1.0])) <= 0.125 / 2 + radius:
            return True
        if pos[2] < 0.0:
            return False
    return False


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--distances", type=float, nargs="+", default=[0.655, 1.755, 4.703, 9.612])
    ap.add_argument("--step-deg", type=float, default=0.05)
    ap.add_argument("--span-deg", type=float, default=1.2)
    args = ap.parse_args(argv)

    offsets = np.arange(-args.span_deg, args.span_deg + 1e-9, args.step_deg)
    print(f"{'distance':>9} {'rk4+20us':>9} {'euler 10ms':>11} {'euler 20us':>11} "
          f"{'env half-width deg':>18} {'scheme delta':>13}")
    for distance in args.distances:
        ring = ChainTargetRing(distance_m=distance, spin_rad_s=0.0)
        plates, _ = ring.state(0.0)
        plate = plates[int(np.argmin(np.linalg.norm(plates - MUZZLE, axis=1)))]
        # centre the sweep on the ballistic solution: the flat geometric angle ignores the drop,
        # which is already 0.7 m at 9.6 m -- sweeping around it would measure nothing
        solution = BallisticSolver(muzzle_offset_m=0.0).solve(plate, SPEED, muzzle_position=MUZZLE)
        assert solution.valid
        flat = float(solution.pitch)
        rk4, euler_fast, euler_ctrl = [], [], []
        for offset in offsets:
            pitch = flat + math.radians(float(offset))
            rk4.append(simulate_shot(MUZZLE, float(solution.yaw), pitch, SPEED,
                                     np.array([plate]), np.array([PLATE_ON])).hit)
            euler_fast.append(euler_hit(plate, pitch, 2.0e-5))
            euler_ctrl.append(euler_hit(plate, pitch, 0.01))
        half = lambda flags: sum(flags) * args.step_deg / 2.0
        print(f"{distance:9.3f} {half(rk4):9.3f} {half(euler_ctrl):11.3f} {half(euler_fast):11.3f} "
              f"{0.5 * (0.125 + 2 * 0.0085) / distance * 180 / math.pi:18.3f} "
              f"{half(euler_ctrl) - half(euler_fast):+13.3f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
