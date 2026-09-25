"""Scoring a candidate must not overwrite the delivered arm's section 23 evidence.

`robustness_report.json` is the section 23 gate's default input and the file the committed docs quote.  The
acceptance chain runs the sweep once per candidate, so with a fixed output name the candidate's numbers land
in the delivered arm's path and a later comparison reads two different arms from one file -- the same family
as the stale-verdict and renamed-weights incidents.

`make_reports.write_robustness_report(out=...)` and `final_verdict.ood_report_path(tag)` split the two: the
delivered arm (`best_actor`) owns the default path, any other candidate gets a tagged one.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import final_verdict                                        # noqa: E402
import make_reports                                         # noqa: E402

REPORTS = ROOT / "evaluation" / "reports"


def test_the_delivered_arm_owns_the_default_ood_path():
    assert final_verdict.ood_report_path("best_actor") == "evaluation/reports/robustness_report.json"
    assert final_verdict.ood_report_path("best_actor_retrain_20260926") == (
        "evaluation/reports/robustness_best_actor_retrain_20260926.json")


def test_the_real_conditions_table_is_tagged_the_same_way():
    """The verdict's step 5 writes the field-prediction table; a candidate must not land on the delivered
    arm's file either."""

    assert final_verdict.real_conditions_path("best_actor") == (
        "evaluation/reports/real_conditions_best_actor_chain.json")
    assert final_verdict.real_conditions_path("candidate_s9") == (
        "evaluation/reports/real_conditions_candidate_s9.json")


def test_the_sweep_writes_where_it_is_told_and_leaves_the_delivered_file_alone(tmp_path, monkeypatch):
    sweep = {"in_distribution": {"hit_rate": 0.5, "shots": 10.0},
             "far_8_12m": {"hit_rate": 0.4, "shots": 9.0}}
    monkeypatch.setattr(make_reports, "ood_sweep", lambda *a, **k: sweep)
    delivered = json.loads((REPORTS / "robustness_report.json").read_text(encoding="utf8"))
    out = tmp_path / "robustness_candidate.json"

    make_reports.write_robustness_report(None, base_lead="ring_track", near_frac=0.0, far_frac=0.25,
                                         fidelity={"static_gate_omega": 0.5}, out=out)

    written = json.loads(out.read_text(encoding="utf8"))
    assert written["in_distribution"]["hit_rate"] == 0.5
    assert written["scored_with"]["fidelity"] == {"static_gate_omega": 0.5}
    assert out.with_suffix(".md").exists()
    # the delivered artefact is untouched: same base and the same measured in-distribution rate
    after = json.loads((REPORTS / "robustness_report.json").read_text(encoding="utf8"))
    assert after == delivered
    assert after["scored_with"]["base_lead"] == "ring_track"
