"""Which deployment-chain switch moved the section 23 numbers? (probe, no files written)

Runs only the two axes that matter for the verdict (in-distribution and the 8-12 m bucket) under four
fidelity sets, so the report's baseline and its worst axis can be attributed instead of guessed at.

Measured 2026-09-26 (seed 5, 128 envs, 200 steps; `in_distribution` / `far_8_12m` / relative drop):

    historical            0.374 / 0.284 / 24.0 %
    gate only             0.372 / 0.285 / 23.4 %
    command path only     0.422 / 0.274 / 34.9 %
    gate + command path   0.431 / 0.277 / 35.7 %
    + envelope (shipped)  0.442 / 0.277 / 37.3 %   <- the delivery is 8/9 in the deployment world

The crossing is the command hold, not the regime gate: the far bucket's absolute rate barely moves while
the in-distribution baseline rises by the hold.  See `docs/STATIC_GATE_TWIN_20260926.md` section 6.
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT, ROOT / "scripts"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from gimbal_lab.envs.chain_vec_env import ChainVecCfg
from make_reports import load_policy, twin_eval

GATE = {"static_gate_omega": 0.5, "static_gate_dwell_s": 0.2, "static_gate_estimator": "id"}
CMD = {"command_period_s": (0.05, 0.05), "cmd_latency_s": (0.02, 0.02)}
ENV = {"ballistic_envelope": True}
SETS = [("historical", {}), ("gate", GATE), ("cmd", CMD), ("gate+cmd", {**GATE, **CMD}),
        ("gate+cmd+envelope", {**GATE, **CMD, **ENV})]


def main() -> int:
    policy = load_policy(ROOT / "checkpoints" / "best_actor.pt")
    base = dict(base_lead="ring_track", near_frac=0.0, far_frac=0.25)
    print(f"{'fidelity':20s} {'in_dist':>8s} {'far_8_12m':>10s} {'rel drop':>9s}")
    for name, fidelity in SETS:
        r_in = twin_eval(policy, ChainVecCfg(**base, **fidelity))
        r_far = twin_eval(policy, ChainVecCfg(**base, **fidelity, distance_m=(8.0, 12.0)))
        drop = (r_in["hit_rate"] - r_far["hit_rate"]) / max(r_in["hit_rate"], 1e-9)
        print(f"{name:20s} {r_in['hit_rate']:8.3f} {r_far['hit_rate']:10.3f} {drop:9.1%}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
