"""The retrain recipe's four pre-registered rules are code, and the current delivery is measured against them.

`scripts/check_retrain_acceptance.py` turns the recipe's prose verdict into a gate.  These tests pin (a) that
each rule can fail on its own, so a green gate cannot come from a rule that never fires, and (b) that the
*delivered* artefacts fail exactly the two rules this workstream already documented (the Static head and the
8-12 m OOD axis) -- the honest baseline the recipe is judged against.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import check_retrain_acceptance as gate          # noqa: E402
from common.config import load_config            # noqa: E402

REPORTS = ROOT / "evaluation" / "reports"
RECIPE = ROOT / "docs" / "RETRAIN_RECIPE_20260926.md"
GAP_BUDGET = float(load_config("evaluation")["acceptance"]["sim2sim_gap_max"])
OOD_BUDGET = float(load_config("curriculum")["progression"]["ood_degradation_budget"])


def _table(static_gap: float = -0.10, head: float = -0.01, spin_delta: float = 0.0) -> dict:
    table = {"Static": {"twin_hit": 0.80 + head, "twin_zero_delta": 0.80,
                        "mujoco_hit": 0.80 + head - static_gap},
             "Translation": {"twin_hit": 0.20, "twin_zero_delta": 0.25, "mujoco_hit": 0.21},
             "High inertia (twin only)": {"twin_hit": 0.30, "twin_zero_delta": 0.31,
                                          "mujoco_hit": None}}
    for spin in (5.0, 10.0, 15.0, 20.0):
        table[f"{spin:g} rad/s spin"] = {"twin_hit": 0.40 + spin_delta, "twin_zero_delta": 0.42,
                                         "mujoco_hit": 0.39}
    return table


def _ood(axis_drop: float = 0.10) -> dict:
    sweep = {"in_distribution": {"hit_rate": 0.50, "shots": 10.0},
             "far_8_12m": {"hit_rate": 0.50 * (1.0 - axis_drop), "shots": 10.0},
             "omega_25": {"hit_rate": 0.48, "shots": 10.0},
             "scored_with": {"axes": ["in_distribution", "far_8_12m", "omega_25"], "fidelity": {}}}
    return sweep


def test_rule_1_needs_the_static_margin_not_just_the_budget():
    ok, rows = gate.rule_1_gap(_table(static_gap=-0.10), GAP_BUDGET)
    assert ok, rows
    # inside the 0.15 budget but with less than 0.03 of margin: the delivered arm's own 0.004 case
    ok, rows = gate.rule_1_gap(_table(static_gap=-0.146), GAP_BUDGET)
    assert not ok
    assert [r for r in rows if r["row"] == "Static" and not r["ok"]]


def test_rule_2_needs_the_static_head():
    assert gate.rule_2_static_head(_table(head=-0.01))[0]
    ok, detail = gate.rule_2_static_head(_table(head=-0.042))
    assert not ok and detail["head"] < gate.STATIC_HEAD_FLOOR


def test_rule_3_needs_every_ood_axis():
    assert gate.rule_3_ood(_ood(0.10), OOD_BUDGET)[0]
    ok, rows = gate.rule_3_ood(_ood(0.40), OOD_BUDGET)
    assert not ok and [r["axis"] for r in rows if not r["within_budget"]] == ["far_8_12m"]


def test_rule_4_compares_the_spinning_rows():
    reference = _table()
    assert gate.rule_4_spin(_table(spin_delta=0.02), reference)[0]
    ok, rows = gate.rule_4_spin(_table(spin_delta=0.05), reference)
    assert not ok and all(not r["ok"] for r in rows)


def test_the_delivered_artefacts_fail_exactly_the_two_documented_rules():
    table = json.loads((REPORTS / "sim2sim_acceptance_best_actor.json").read_text(encoding="utf8"))
    ood = json.loads((REPORTS / "robustness_report.json").read_text(encoding="utf8"))
    checks = {"1": gate.rule_1_gap(table, GAP_BUDGET)[0],
              "2": gate.rule_2_static_head(table)[0],
              "3": gate.rule_3_ood(ood, OOD_BUDGET)[0],
              "4": gate.rule_4_spin(table, table)[0]}
    assert checks == {"1": True, "2": False, "3": False, "4": True}, checks


def test_the_recipe_points_at_the_gate():
    text = RECIPE.read_text(encoding="utf8")
    assert "check_retrain_acceptance.py" in text, (
        "the recipe's four rules live in that script; the two have to reference each other")
