"""Every score-bearing artefact a gate reads must say whose score it is (goal sections 15/23/38).

This is the systematic version of a defect found four times by hand in one session (a report mixing two runs,
a training JSON with no configuration, a delivery note comparing two protocols, a MuJoCo report left at the
file default).  Scanning all score-bearing JSONs found 126 with identity and 15 without; most of the 15 are
historical, but two are inputs the current pipeline reads:

* robustness_report.json is the section 23 gate input, and it had no identity at all -- which is exactly how
  the gate once printed v47_s3 numbers inside a v47_s5 verdict (the incident documented in final_verdict.py);
* final_comparison.json is the section 19 comparison input.

Both generators now record what they scored, and this test holds the line for the inputs rather than for the
whole historical archive.
"""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "evaluation" / "reports"

# the artefacts the sealed pipeline actually consumes
PIPELINE_INPUTS = ("robustness_report.json", "final_comparison.json")


def test_the_pipeline_inputs_record_what_they_scored():
    for name in PIPELINE_INPUTS:
        payload = json.loads((REPORTS / name).read_text(encoding="utf8"))
        assert "scored_with" in payload, name
        assert payload["scored_with"], name


def test_the_gate_input_says_which_base_and_buckets_it_used():
    """Without this the gate cannot tell whose sweep it is reading."""

    payload = json.loads((REPORTS / "robustness_report.json").read_text(encoding="utf8"))
    scored = payload["scored_with"]
    assert scored["base_lead"] == "ring_track"
    assert float(scored["far_frac"]) == 0.25
    assert len(scored["axes"]) >= 9


def test_the_comparison_input_names_the_checkpoint_it_compared():
    payload = json.loads((REPORTS / "final_comparison.json").read_text(encoding="utf8"))
    assert payload["checkpoints"] == ["checkpoints\\best_actor.pt"]


def test_the_generators_themselves_inject_identity():
    """Regenerating must not drop it, so the property lives in the writers rather than in the files."""

    for script in ("make_reports.py", "final_comparison.py"):
        source = (ROOT / "scripts" / script).read_text(encoding="utf8")
        assert "scored_with" in source, script