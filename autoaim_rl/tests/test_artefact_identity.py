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

import hashlib
import json
import re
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


def test_the_conformance_index_points_at_the_current_delivery():
    """The index claimed ``best_actor_v38_track_s7.pt`` *was* ``checkpoints/best_actor.pt`` for a day
    after the delivery moved to v47 -- so a reader re-freezing from the documented command would have
    rolled the delivery back a generation.  Measured 2026-09-25."""

    doc = (ROOT / "docs" / "GOAL_CONFORMANCE.md").read_text(encoding="utf8")
    declared = re.findall(r"`(best_actor_v[A-Za-z0-9_]*\.pt)`\s*（=\s*`checkpoints/best_actor\.pt`", doc)
    assert declared, "the index must name which checkpoint checkpoints/best_actor.pt currently is"
    current = hashlib.sha256((ROOT / "checkpoints" / "best_actor.pt").read_bytes()).hexdigest()
    for name in set(declared):
        path = ROOT / "checkpoints" / name
        assert path.exists(), name
        assert hashlib.sha256(path.read_bytes()).hexdigest() == current, (
            f"GOAL_CONFORMANCE.md equates checkpoints/best_actor.pt with {name}, but they differ")


def test_the_top_level_verdict_is_not_older_than_the_table_it_quotes():
    """FINAL_VERDICT.md embeds a copy of the twelve-row table, and on 2026-09-25 it was four hours
    stale: written 17:51, table regenerated 21:16 after the row-definition fix, so the verdict still
    showed the pre-alignment Translation (-0.114) and Spin+move (-0.357) rows.  Quoting a table means
    quoting *that* table -- re-run scripts/final_verdict.py after regenerating one."""

    verdict = (REPORTS / "FINAL_VERDICT.md").stat().st_mtime
    table = (REPORTS / "sim2sim_acceptance_best_actor.json").stat().st_mtime
    assert verdict >= table, (
        "FINAL_VERDICT.md is older than sim2sim_acceptance_best_actor.json; re-run "
        "scripts/final_verdict.py so the verdict quotes the current table")


def test_the_isaac_reports_name_the_plant_they_measured():
    """The Isaac physics acceptance has to describe a plant *revision*, not "the plant".

    Measured 2026-09-25: ``isaac_gimbal_chain.py`` had been writing ``plant_path`` / ``plant_sha256`` /
    ``physics_engine`` for a while, but the committed report predated that and contained none of them,
    while ``GOAL_CONFORMANCE.md`` cited it as the Isaac evidence.  Re-running it refreshed the file and
    reproduced the acceptance numbers (torque probe 2.468258798 rad/s^2, p95 yaw 0.05389 deg).  The
    hash is recomputed here against the asset on disk, so changing ``gimbal.xml`` without re-running the
    acceptance fails this test instead of silently leaving the old report in place.
    """

    for name in ("isaac_gimbal_chain.json", "isaac_eval.json"):
        payload = json.loads((REPORTS / name).read_text(encoding="utf8"))
        for key in ("plant_path", "plant_sha256", "physics_engine"):
            assert key in payload, (name, key)
        plant = (ROOT / payload["plant_path"]).read_bytes()
        assert payload["plant_sha256"] == hashlib.sha256(plant).hexdigest(), name
        assert payload["physics_engine"] == "isaac_lab_physx", name

def test_the_rollback_archive_keeps_the_weights_its_graph_loads():
    """``exports/actor_incumbent_v38_s7.onnx`` loads its weights from ``exports/actor.onnx.data``.

    That is the rollback pair of DELIVERY_DECISION_20260924 (the incumbent was a copy of ``actor.onnx`` before
    the delivered arm took the name), and ONNX never checksums external data: re-exporting to
    ``--out exports/actor.onnx`` overwrites the weights of the *archived* arm without touching its graph.  The
    swap was measured on 2026-09-25: the incumbent went from 1.19e-7 m aim error to 1.67e-1 m and its fire
    logit moved by 5.4, silently.  The two archives of that arm must stay byte-identical.
    """

    graph = (ROOT / "exports" / "actor_incumbent_v38_s7.onnx").read_bytes()
    assert {m.decode() for m in re.findall(rb"[A-Za-z0-9_.\-]+\.onnx\.data", graph)} == {"actor.onnx.data"}
    weights = hashlib.sha256((ROOT / "exports" / "actor.onnx.data").read_bytes()).hexdigest()
    twin = hashlib.sha256((ROOT / "exports" / "actor_v38_track_s7.onnx.data").read_bytes()).hexdigest()
    assert weights == twin

def test_the_refresh_paths_know_which_distance_protocol_the_reports_used():
    """`finalize_delivery.py` rebuilds reports from the *existing* eval bundle, so it has to say what that
    bundle was scored with -- and `final_verdict.py` has to be able to write the grid-matched one."""

    finalize = (ROOT / "scripts" / "finalize_delivery.py").read_text(encoding="utf8")
    assert "scored_with.twin_on_grid" in finalize
    assert "WARNING" in finalize and "twin_on_grid" in finalize
    verdict = (ROOT / "scripts" / "final_verdict.py").read_text(encoding="utf8")
    assert "--twin_on_grid" in verdict and '"--twin_on_grid"' in verdict

def test_the_two_lines_are_documented_as_different_tasks():
    """The delivered artefact is the *twin* line's (21-D observation, hit-point residual).  The Isaac line
    under `isaac/autoaim/` is a different contract (a wider observation and a yaw/pitch *rate* command), so
    the section 22 "Isaac" column is the twin, not that environment.  A reader who assumes otherwise would
    plan a cross-check that cannot run, so the index has to say it and this test holds the two sidecars
    apart."""

    index = (ROOT / "docs" / "GOAL_CONFORMANCE.md").read_text(encoding="utf8")
    assert "两条线的关系" in index
    delivered = json.loads((ROOT / "exports" / "actor.json").read_text(encoding="utf8"))
    isaac = json.loads((ROOT / "deploy" / "autoaim_actor_isaac_rl_v13.json").read_text(encoding="utf8"))
    assert delivered["obs_dim"] == 21 and len(delivered["action_layout"]) == 4
    assert delivered.get("base_lead") == "ring_track"
    assert int(isaac["obs_dim"]) != int(delivered["obs_dim"])
    assert "yaw_rate_cmd" in " ".join(isaac["action_layout"])
