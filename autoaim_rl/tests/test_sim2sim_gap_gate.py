"""The section 22 gate has to use the *configured* budget, not whichever number a reader assumes.

The committed table is re-judged here rather than trusted: it read ``exit 1`` (Static -0.311) until
2026-09-25, when the ring tracker's rate bug and the twin/MuJoCo distance-grid mismatch were both fixed;
2026-09-26 then put the deployment regime rule (``configs/deployment.yaml`` -> ``regime``) into *both*
columns, which is what the robot actually runs -- that moved Static to -0.114, i.e. 0.036 of margin (the
gate-off control at ``sim2sim_acceptance_best_actor_gate_off.json`` sits at 0.004), and the tightest row is
now High latency at +0.145.  This test fails if any comparable row drifts back out.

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
    assert "scored_with" not in out, "the protocol block is metadata, not a scenario row"
    # 2026-09-25 later: the tracker fix (RING_TRACK_RATE_20260925.md) and the distance-grid fix
    # (SIM2SIM_DISTANCE_GRID_20260925.md) brought every comparable row inside the configured budget, so
    # the committed table now *passes* -- the assertion is that it is judged, not that it is red.  The
    # margins are thin (Static -0.146 against 0.15, High latency +0.142), which is why the doc says so.
    assert code == 0, out
    assert "OUT OF BUDGET" not in out
    assert "every comparable row inside the budget" in out
    for row in ("Translation", "Spin + move", "10 rad/s spin"):
        assert row in out


def test_the_index_status_cell_quotes_the_committed_table():
    """Measured 2026-09-26: the section 22 *status cell* still carried the pre-gate numbers (Static -0.146,
    margin 0.004) after the table had been re-scored in the deployment world (-0.114, margin 0.036), and the
    section 23 row has had exactly this pin since 2026-09-25.  A reader trusts the index, so the two numbers
    it quotes have to come from the artefact the gate reads.
    """

    budget = float(load_config("evaluation")["acceptance"]["sim2sim_gap_max"])
    table = json.loads(TABLE.read_text(encoding="utf8"))
    static = next(r for r in gap_rows(table, budget) if r["row"] == "Static")
    doc = (ROOT / "docs" / "GOAL_CONFORMANCE.md").read_text(encoding="utf8")
    status = next(line for line in doc.splitlines() if line.startswith("| §22 ")).split("|")[3]
    flat = status.replace("−", "-")            # the index writes the Unicode minus
    assert f"{static['gap']:+.3f}" in flat, (static["gap"], status)
    assert f"{budget - abs(static['gap']):.3f}" in flat, (budget - abs(static["gap"]), status)


def test_the_committed_table_declares_the_protocol_it_was_scored_on():
    """The first committed version carried no protocol at all -- and had the wrong base in it.

    Measured 2026-09-25: the twelve-row table reproduces exactly under ``--base_lead ring`` (the CLI
    default) while the delivered policy corrects ``ring_track``, so the policy was being scored on a
    base it was never trained for and nothing in the artefact said so.  ``scored_with`` now travels
    with the numbers.
    """

    scored = json.loads(TABLE.read_text(encoding="utf8"))["scored_with"]
    assert scored["base_lead"] == "ring_track"
    assert float(scored["near_frac"]) == 0.0 and float(scored["far_frac"]) == 0.25
    assert Path(scored["checkpoint"]).name == "best_actor.pt"
    assert Path(scored["onnx"]).name == "actor.onnx"
    assert len(scored["mujoco_seeds"]) >= 3


def test_the_committed_markdown_quotes_the_json():
    """The .md is generated from the JSON, so a hand edit has to fail instead of drifting."""

    payload = json.loads(TABLE.read_text(encoding="utf8"))
    text = TABLE.with_suffix(".md").read_text(encoding="utf8")
    seen = 0
    for line in text.splitlines():
        if not line.startswith("|"):
            continue
        cells = [cell.strip() for cell in line.split("|")[1:-1]]
        if len(cells) != 7:
            continue
        row = payload.get(cells[0])
        if not isinstance(row, dict):
            continue
        seen += 1
        assert cells[1] == f"{row['twin_hit']:.3f}", (cells[0], cells[1])
        assert cells[2] == f"{row['twin_zero_delta']:.3f}", (cells[0], cells[2])
        assert cells[3] == f"{row['twin_hits_per_episode']:.2f}", (cells[0], cells[3])
        if row["mujoco_hit"] is None:
            assert cells[4] == "-" and cells[6] == "-", cells
        else:
            assert cells[4] == f"{row['mujoco_hit']:.3f}", (cells[0], cells[4])
            assert cells[6] == f"{row['twin_hit'] - row['mujoco_hit']:+.3f}", (cells[0], cells[6])
    assert seen == 12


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


def test_the_verdict_regenerates_the_table_with_the_same_base():
    """Measured 2026-09-25: ``final_verdict.py`` re-ran the twelve-row table *without* ``--base_lead``.

    That silently fell back to the CLI default ``ring`` while the delivered policy corrects
    ``ring_track``, so every verdict embedded a table scored on a base the actor was never trained for
    (and the artefact carried no protocol to notice it with).  The invocation is asserted, not trusted.
    """

    import ast

    source = (ROOT / "scripts" / "final_verdict.py").read_text(encoding="utf8")
    invocations = []
    for node in ast.walk(ast.parse(source)):
        for candidate in ([node] if isinstance(node, ast.List) else []):
            literals = [getattr(element, "value", None) for element in candidate.elts]
            if "scripts/sim2sim_acceptance_table.py" in literals:
                invocations.append(literals)
    assert invocations, "final_verdict.py no longer runs the acceptance table"
    for literals in invocations:
        assert "--base_lead" in literals, literals


def test_the_distance_mix_reproduces_the_twin_bucket_mix():
    """The delivered arm trains with ``far_frac 0.25``, so a single 5 m column is a different question.

    The twin draws each environment's range log-uniformly and moves a quarter of them into the 7.7-12 m
    bucket; the independent engine takes one fixed distance per run, so the list has to carry the same
    number of draws per bucket.  Measured 2026-09-25 on the Static row: 0.920 at 5 m alone against 0.881
    over the mix.
    """

    from sim2sim_acceptance_table import distance_mix

    mix = distance_mix(0.0, 0.25)
    assert len(mix) == 4                      # three quantiles of the base bucket, one of the far bucket
    assert mix[0] < 1.0 < mix[1] < 2.5 < mix[2] < 7.7 < mix[3] <= 12.0
    base_only = distance_mix(0.0, 0.0)
    assert len(base_only) == 4 and base_only[-1] < 7.7
    with_near = distance_mix(0.2, 0.25)
    assert len(with_near) == 4 and with_near[0] < 1.2


def test_the_table_exposes_the_distance_mix_switch():
    source = (ROOT / "scripts" / "sim2sim_acceptance_table.py").read_text(encoding="utf8")
    assert '"--distance-mix"' in source
    assert "distance_mix(args.near_frac" in source
