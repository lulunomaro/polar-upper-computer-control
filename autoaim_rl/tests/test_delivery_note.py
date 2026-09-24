"""The delivery note must quote comparable numbers, and the ones the artifacts contain (goal sections 22/38).

Found while auditing the document a deployer actually reads: its headline comparison quoted 28.29 for the
delivered arm against 26.67 for the predecessor, but those came from different protocols -- 28.29 was scored
with --far_frac 0 (no 8-12 m bucket) while the delivered recipe trains with --far_frac 0.25, and 26.67 came
from a base `ring` protocol recorded elsewhere.  Re-measured on one protocol:

    v47 (delivered)   25.61   head -0.59
    v38_s7 (previous) 23.86   head -2.32

The promotion stands, but the evidence has to be that pair.  These tests tie the note to the artifacts so it
cannot drift back.
"""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "evaluation" / "reports"
NOTE = ROOT / "docs" / "DELIVERY_NOTE_20260924.md"


def _totals(name: str) -> tuple[float, float]:
    report = json.loads((REPORTS / name).read_text(encoding="utf8"))
    rows = report["ablation_delta_zero"]
    policy = sum(v["policy"]["hits_per_episode"] for v in rows.values())
    base = sum(v["policy_zero_delta"]["hits_per_episode"] for v in rows.values())
    return policy, base


def test_the_delivered_arm_beats_its_predecessor_on_one_protocol():
    delivered, delivered_base = _totals("eval_best_actor.json")
    previous, previous_base = _totals("armcmp_incumbent_v38_s7_delivery_protocol.json")
    assert delivered > previous, (delivered, previous)
    # both heads are negative, and the delivered one is measurably less so
    assert (previous - previous_base) < (delivered - delivered_base)


def test_both_numbers_were_produced_with_the_training_distribution():
    for name in ("eval_best_actor.json", "armcmp_incumbent_v38_s7_delivery_protocol.json"):
        scored = json.loads((REPORTS / name).read_text(encoding="utf8"))["scored_with"]
        assert float(scored["far_frac"]) == 0.25, name
        assert scored["base_lead"] == "ring_track", name


def test_the_note_quotes_the_comparable_pair_and_not_the_cross_protocol_one():
    text = NOTE.read_text(encoding="utf8")
    assert "25.61" in text and "23.86" in text
    assert "28.29（v47）对 26.67（v38）" in text, "the correction should say what it replaced"
    assert "far_frac=0" in text or "`--far_frac 0`" in text


def test_the_note_no_longer_claims_the_frame_convention_is_the_blocker():
    """That was solved from the archive; the actual blocker is the missing range."""

    text = NOTE.read_text(encoding="utf8")
    assert "坐标系不明" in text and "没有距离" in text
    assert "cmd_yaw = +1.0016" in text