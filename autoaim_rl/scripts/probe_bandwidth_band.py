"""How much of the twin's row values depend on its plant band being twice the measured one? (probe)

`ChainVecCfg.bandwidth_hz_range` defaults to (0.6, 4.0) Hz on purpose (documented at the field): the real
yaw loop was identified at 0.8-1.9 Hz, but the twin's first-order lag is not a PID-driven axis, so the
default stays wide and "callers pass the measured range when scoring against reality".  No caller can: no
entry point exposes the knob.  This measures what that costs on the delivered checkpoint.

Measured 2026-09-26 (delivered checkpoint, 3 eval seeds x 128 envs x 200 steps, deployment chain on):

    band                 spin 0   spin 5   spin 10   spin 20
    historical (0.6-4.0)  0.775    0.311     0.455     0.415
    measured (0.8-1.9)    0.771    0.297     0.446     0.433
    delta                -0.004   -0.014    -0.009    +0.019

Every delta is inside the per-seed spread (+-0.02-0.03), so the documented-but-unreachable band is *not* a
material cost on these rows -- which is why this stays a knob to add, not an incident.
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
BANDS = [("historical (0.6-4.0)", (0.6, 4.0)), ("measured (0.8-1.9)", (0.8, 1.9))]
SPINS = [0.0, 5.0, 10.0, 20.0]


def main() -> int:
    policy = load_policy(ROOT / "checkpoints" / "best_actor.pt")
    print(f"{'band':22s} {'spin':>6s} {'mean':>7s} {'seeds':>24s} {'delta':>7s}")
    reference = {}
    for label, band in BANDS:
        for spin in SPINS:
            cfg = ChainVecCfg(spin_rad_s=(spin, spin), base_lead="ring_track", near_frac=0.0,
                              far_frac=0.0, bandwidth_hz_range=band, **CHAIN)
            rates = [twin_eval(policy, cfg, seed=seed)["hit_rate"] for seed in (1, 2, 3)]
            mean = float(np.mean(rates))
            delta = "" if label.startswith("historical") else f"{mean - reference[spin]:+.3f}"
            if label.startswith("historical"):
                reference[spin] = mean
            print(f"{label:22s} {spin:6.1f} {mean:7.3f} {str(['%.3f' % r for r in rates]):>24s} {delta:>7s}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
