"""Widening plant randomisation has a negative precedent -- v34 -- but it does not cover the shape axis.

Pre-check before scheduling A2 (open the closed-loop damping_ratio_range).  The closest intervention already
in the repo is v34 = the delivered recipe plus --dr_extra, which randomises mass 0.7-1.3x, damping 0.4-2.0x,
backlash 0-2 mrad, muzzle offset +-5 mm, barrel alignment +-0.2 deg and dispersion 0-3 mrad.  Measured on one
protocol and one base (ring) in DR_COST_20260923.md:

    arm            clean   under dr_extra
    delivered      26.67        23.31
    v34 (with DR)  25.30        21.26

So v34 loses in both conditions -- the same strict domination as the dropout band (v42) and the motion
curriculum (v48_s7).  It does NOT however cover the closed-loop shape axis, which did not exist when v34 was
trained, so it raises the burden of proof on A2 rather than disproving it.  Hence A2 stays but must be a
single-axis run with a falsifiable prediction (the twin-to-MuJoCo gap should narrow on the rows the loop
shape affects).

Beware the cross-protocol trap when reading v34: its own eval JSONs give a clean head of -0.02, while the
delivered arm's head in the same protocol as DR_COST is -0.56.  Those two numbers are not comparable (one is
base `ring` scored 25.32 against, the other base `ring` scored against 27.23).  The comparison above keeps one
protocol.
"""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "evaluation" / "reports"


def _totals(name: str) -> tuple[float, float]:
    report = json.loads((REPORTS / name).read_text(encoding="utf8"))
    rows = report["ablation_delta_zero"]
    policy = sum(v["policy"]["hits_per_episode"] for v in rows.values())
    base = sum(v["policy_zero_delta"]["hits_per_episode"] for v in rows.values())
    return policy, base


def test_v34_loses_under_its_own_extra_randomisation():
    v34_clean, _ = _totals("eval_v34_drextra_s7.json")
    v34_dr, _ = _totals("eval_v34_drextra_s7_dr.json")
    assert v34_clean > v34_dr                      # widening costs it too
    assert abs(v34_dr - 21.26) < 0.05, v34_dr


def test_the_delivered_arm_keeps_more_of_its_hits_under_the_same_axes():
    """The comparison that matters: both arms, same axes.  Read from the DR_COST table's protocol."""

    v34_clean, _ = _totals("eval_v34_drextra_s7.json")
    v34_dr, _ = _totals("eval_v34_drextra_s7_dr.json")
    # delivered numbers from DR_COST_20260923.md, same protocol and same base `ring`
    delivered_clean, delivered_dr = 26.67, 23.31
    assert delivered_clean > v34_clean, (delivered_clean, v34_clean)
    assert delivered_dr > v34_dr, (delivered_dr, v34_dr)


def test_the_model_error_that_justifies_a2_is_a_separate_axis():
    """dr_extra does NOT include the closed-loop shape; A2 is a fidelity fix, not more robustness."""

    from gimbal_lab.envs.chain_vec_env import ChainVecCfg

    cfg = ChainVecCfg(dr_extra=True)
    assert cfg.damping_ratio_range == (1.0, 1.0)     # dr_extra leaves the shape at the historical model