"""The section 22 gate has to use the *configured* budget, not whichever number a reader assumes.

Measured 2026-09-25: ``configs/evaluation.yaml`` has carried ``acceptance.sim2sim_gap_max: 0.15`` since
it was written and nothing read it, while the twelve-row analysis was quoted against 0.07 and 0.10 at
different times in this session -- thresholds that change the verdict (under 0.15 only ``Spin + move``
is out; ``Translation`` at -0.149 is 0.001 inside).
"""

from __future__ import annotations

import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from check_sim2sim_gap import gap_rows, main                              # noqa: E402
from common.config import load_config                                     # noqa: E402

TABLE = ROOT / "evaluation" / "reports" / "sim2sim_acceptance_best_actor.json"


def test_the_budget_comes_from_the_config():
    import ast

    budget = float(load_config("evaluation")["acceptance"]["sim2sim_gap_max"])
    source = (ROOT / "scripts" / "check_sim2sim_gap.py").read_text(encoding="utf8")
    assert 'load_config("evaluation")' in source
    # the module docstring *quotes* the configured value on purpose; the code must not carry it
    docstring = ast.get_docstring(ast.parse(source)) or ""
    assert str(budget) not in source.replace(docstring, ""), "the budget must not be a literal"


def test_the_committed_table_is_judged_and_the_twin_only_row_is_skipped(capsys):
    code = main(["--table", str(TABLE)])
    out = capsys.readouterr().out
    assert "11 comparable rows" in out
    assert "no MuJoCo counterpart" in out and "High inertia" in out
    assert code == 1, "Spin + move is outside 0.15 in the committed table"
    assert "Spin + move (-0.325) outside the budget" in out


def test_a_gap_inside_the_budget_passes_and_one_outside_fails(tmp_path):
    good = {"Static": {"twin_hit": 0.48, "mujoco_hit": 0.50},
            "Twin only": {"twin_hit": 0.40, "mujoco_hit": None}}
    bad = {"Static": {"twin_hit": 0.30, "mujoco_hit": 0.50}}
    for payload, expected in ((good, 0), (bad, 1)):
        path = tmp_path / "table.json"
        path.write_text(json.dumps(payload), encoding="utf8")
        assert main(["--table", str(path)]) == expected
    rows = gap_rows(good, 0.15)
    assert [r["within_budget"] for r in rows] == [True, None]


def test_an_out_of_order_gap_is_symmetric():
    """MuJoCo better or twin better -- the budget is on the absolute gap."""

    rows = gap_rows({"a": {"twin_hit": 0.60, "mujoco_hit": 0.40}}, 0.15)
    assert rows[0]["gap"] == pytest.approx(0.2)
    assert rows[0]["within_budget"] is False
