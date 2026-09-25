"""The twin's aim error *at the moment a shot leaves*, next to the harness's own number.

The section 22 Static row is the one row still outside the budget, and the previous probes narrowed it to
the twin's own aim/control path: its delta=0 reference is lower than the harness's, domain randomisation
off does not move it, and the two projectile integrators agree to 0.025 deg of aim.  The twin reports a
mean tracking error over *all* frames while the harness reports ``fire_error_deg_median``/``p95`` at the
shots, so the two numbers were never comparable.  This probe records the twin's tracking error on the
ticks a projectile actually spawns (``fire_timer`` jumps to 0.1, chain_vec_env line 1262) and prints the
same percentiles.

    python scripts/probe_fire_time_error.py --distance 4.703
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv      # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--distance", type=float, default=4.703)
    ap.add_argument("--spin", type=float, default=0.0)
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--num-envs", type=int, default=128)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--dr-scale", type=float, default=0.0)
    args = ap.parse_args(argv)

    dt = 1.0 / ChainVecCfg().control_hz
    cfg = ChainVecCfg(spin_rad_s=(args.spin, args.spin), distance_m=(args.distance, args.distance),
                      base_lead="ring_track", episode_seconds=args.seconds, dr_scale=args.dr_scale,
                      near_frac=0.0, far_frac=0.0)
    env = ChainVecEnv(num_envs=args.num_envs, cfg=cfg, seed=args.seed, device="cpu")
    env.reset()
    action = np.zeros((args.num_envs, 4), np.float32)
    action[:, 3] = 1.0                      # fire whenever the gate allows: the delta=0 ablation

    errors, frames = [], 0
    info = {}
    prev_timer = env.fire_timer.clone()
    for _ in range(int(round(args.seconds / dt))):
        _, _, _, _, _, info = env.step(action)
        spawned = (env.fire_timer > prev_timer + 1e-6)
        prev_timer = env.fire_timer.clone()
        if bool(spawned.any()):
            errors.extend(env.tracking_error_deg[spawned].detach().cpu().numpy().tolist())
        frames += 1

    array = np.array(errors)
    print(f"distance {args.distance:g} m, spin {args.spin:g} rad/s, dr_scale {args.dr_scale:g}")
    print(f"  shots recorded        {array.size}")
    print(f"  fire-time error median {np.median(array):.3f} deg")
    print(f"  fire-time error p95    {np.percentile(array, 95):.3f} deg")
    print(f"  hit rate (env)         {info['hit_rate']:.3f}   shots/episode {info['shots']:.2f}")
    print(f"  mean tracking error    {info['tracking_error_deg']:.3f} deg (all frames, what the table quoted)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
