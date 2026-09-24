"""The two section 37 evaluation reports must say which plant and which policy they describe.

Audited both.  isaac_eval.json carried no identity at all -- no asset path, no hash, no date -- while
describing the section 6 gimbal model, so editing the MJCF would leave it silently describing the old plant.
mujoco_eval.json did carry identity (policy_path exports/actor.onnx, base_lead ring_track) but had been left
at the file default protocol, one 3 s pass, showing 17 shots in a row where the acceptance table quotes 115;
regenerating it at the acceptance protocol removes the "which protocol is this" ambiguity.

Both are fixed; these tests tie them to the current plant and policy.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "evaluation" / "reports"


def test_the_isaac_report_names_the_plant_it_measured():
    report = json.loads((REPORTS / "isaac_eval.json").read_text(encoding="utf8"))
    for key in ("plant_path", "plant_sha256", "physics_engine", "isaac_lab_version"):
        assert report.get(key), key


def test_the_isaac_report_hash_matches_the_plant_on_disk():
    """Editing the MJCF must invalidate the report rather than leave it describing the old asset."""

    report = json.loads((REPORTS / "isaac_eval.json").read_text(encoding="utf8"))
    plant = ROOT / report["plant_path"]
    assert plant.exists()
    assert hashlib.sha256(plant.read_bytes()).hexdigest() == report["plant_sha256"]


def test_the_mujoco_report_names_the_policy_and_the_base_it_was_scored_on():
    report = json.loads((REPORTS / "mujoco_eval.json").read_text(encoding="utf8"))
    assert Path(report["policy_path"]).name == Path("exports/actor.onnx").name
    assert report["policy"] == "onnx"
    assert report["base_lead"] == "ring_track"
    assert report["asset"].endswith("gimbal.xml")


def test_the_mujoco_report_uses_the_acceptance_protocol_not_the_file_default():
    """Three seeds at 6 s, so a row cannot be misread as the 17-shot single pass it used to hold."""

    report = json.loads((REPORTS / "mujoco_eval.json").read_text(encoding="utf8"))
    assert len(report["seeds"]) == 3
    assert float(report["seconds"]) == 6.0
    assert len(report["scenarios"]) == 5
    for name, row in report["scenarios"].items():
        assert row["shots"] > 90, (name, row["shots"])