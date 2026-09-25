"""What does the twin's *training* latency band cost on the delivered rows? (probe, no files written)

`ChainVecCfg` defaults to `min_latency_s = 0.005`, `max_latency_s = 0.12`, i.e. the twin trains from 5 ms
while the measured band in `configs/domain_randomization.yaml` starts at 40 ms
(`perception.latency_s: 0.040-0.120`, measured).  No entry point can set the band -- the trainer has no
latency flag -- so every twin artefact, the delivered one included, trained with the extra easy tail.

This measures the *scoring* sensitivity of the delivered checkpoint to that band (same rollout protocol as
`scripts/probe_bandwidth_band.py`: 3 eval seeds x 128 envs x 200 steps, deployment chain on).

Measured 2026-09-26:

    band                spin 0   spin 5   spin 10   spin 20
    twin default 5-120    0.775    0.311     0.455     0.415
    measured 40-120       0.774    0.296     0.486     0.421
    delta                -0.001   -0.015    +0.031    +0.006

Removing the 5-40 ms tail moves three of the four rows by no more than the per-seed spread (+-0.02), and the
10 rad/s row by +0.031 -- one row, one direction, no mechanism claimed.  So, as with the bandwidth band, this
is a knob to add rather than an incident; unlike that one it is also a *distribution bias* worth deciding on
deliberately, because roughly a third of the twin's training latencies (5-40 ms of a 5-120 ms uniform band)
are easier than anything the robot was measured at.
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
BANDS = [("twin default 5-120", (0.005, 0.120)), ("measured 40-120", (0.040, 0.120))]
SPINS = [0.0, 5.0, 10.0, 20.0]


def main() -> int:
    policy = load_policy(ROOT / "checkpoints" / "best_actor.pt")
    print(f"{'band':20s} {'spin':>6s} {'mean':>7s} {'seeds':>24s} {'delta':>7s}")
    reference: dict = {}
    for label, band in BANDS:
        for spin in SPINS:
            cfg = ChainVecCfg(spin_rad_s=(spin, spin), base_lead="ring_track", near_frac=0.0,
                              far_frac=0.0, min_latency_s=band[0], max_latency_s=band[1], **CHAIN)
            rates = [twin_eval(policy, cfg, seed=seed)["hit_rate"] for seed in (1, 2, 3)]
            mean = float(np.mean(rates))
            delta = "" if label.startswith("twin default") else f"{mean - reference[spin]:+.3f}"
            if label.startswith("twin default"):
                reference[spin] = mean
            print(f"{label:20s} {spin:6.1f} {mean:7.3f} {str(['%.3f' % r for r in rates]):>24s} "
                  f"{delta:>7s}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
