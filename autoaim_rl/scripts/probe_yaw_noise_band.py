"""The twin's yaw noise is 3-10x the measured band: what does that cost on the delivered rows? (probe)

`ChainVecCfg.yaw_sigma_deg` defaults to (2.0, 5.0) deg, while `configs/domain_randomization.yaml` carries
`perception.angle_sigma_rad: 0.002-0.020` -- i.e. 0.11-1.15 deg, the direction jitter measured on the real
logs.  Training inside a *noisier* band than reality is the safe direction (the dropout and false-target
gaps were the dangerous one: training cleaner than the robot), but it still means every twin number is read
against a harder-than-real sensor, so it is worth knowing how much harder.

Same rollout protocol as the other band probes (3 eval seeds x 128 envs x 200 steps, deployment chain on).

Measured 2026-09-26:

    band                     spin 0   spin 5   spin 10   spin 20
    twin default 2-5 deg      0.775    0.311     0.455     0.415
    measured 0.11-1.15 deg    0.793    0.304     0.453     0.411
    delta                    +0.018   -0.007    -0.002    -0.004

Every delta is inside the per-seed spread (+-0.02), so the twin's over-noisy yaw band is not what is holding
its numbers down -- the *safe* direction of a distribution mismatch costs nothing measurable here, which is
worth knowing before anyone "fixes" it and reshapes the training distribution for a rounding error.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT, ROOT / "scripts"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from gimbal_lab.envs.chain_vec_env import ChainVecCfg
from make_reports import load_policy, twin_eval

CHAIN = {"static_gate_omega": 0.5, "static_gate_dwell_s": 0.2, "static_gate_estimator": "id",
         "command_period_s": (0.05, 0.05), "cmd_latency_s": (0.02, 0.02), "ballistic_envelope": True}
BANDS = [("twin default 2-5 deg", (2.0, 5.0)),
         ("measured 0.11-1.15 deg", (np.rad2deg(0.002), np.rad2deg(0.020)))]
SPINS = [0.0, 5.0, 10.0, 20.0]


def main() -> int:
    policy = load_policy(ROOT / "checkpoints" / "best_actor.pt")
    print(f"{'band':24s} {'spin':>6s} {'mean':>7s} {'seeds':>24s} {'delta':>7s}")
    reference: dict = {}
    for label, band in BANDS:
        for spin in SPINS:
            cfg = ChainVecCfg(spin_rad_s=(spin, spin), base_lead="ring_track", near_frac=0.0,
                              far_frac=0.0, yaw_sigma_deg=band, **CHAIN)
            rates = [twin_eval(policy, cfg, seed=seed)["hit_rate"] for seed in (1, 2, 3)]
            mean = float(np.mean(rates))
            delta = "" if label.startswith("twin default") else f"{mean - reference[spin]:+.3f}"
            if label.startswith("twin default"):
                reference[spin] = mean
            print(f"{label:24s} {spin:6.1f} {mean:7.3f} {str(['%.3f' % r for r in rates]):>24s} "
                  f"{delta:>7s}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
