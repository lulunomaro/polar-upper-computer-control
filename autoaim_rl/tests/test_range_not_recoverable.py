"""The range cannot be recovered from the logged gimbal command (goal sections 10/27).

The archive stores the target as a unit direction, so a replay needs the range from somewhere.  One
candidate was the command itself: if cmd_pitch carried the ballistic drop compensation, the offset between
it and the direct elevation would grow with range and could be inverted.

Discriminating measurement (offset = cmd_pitch + direct elevation, which is a constant iff there is no
range-dependent term and no hidden attitude term):

    capture        usable frames   elevation span    offset median   p05..p95 span
    long 46 s          22327        -34.0..-5.1 deg      -9.22 deg        4.82 deg
    short baseline      2306        -24.1..+7.1 deg      -6.61 deg        2.29 deg

The offset is neither constant (4.8 deg spread in the long capture, where the operator moved the plate) nor
sign-correct for a drop term, which would aim HIGHER; it is ~9 deg LOWER, i.e. the att.pitch term in the
bridge's cmd_pitch = state.pitch - (elev + att.pitch).  With no attitude column in the archive the two
cannot be separated, so the range is not recoverable and a replay needs a capture that logs the position.
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(ROOT / "scripts"))

from check_capture_sufficiency import AXES                                # noqa: E402


def test_range_is_listed_as_a_required_capture_axis():
    axes = {name: needs for name, needs in AXES}
    assert "range_m" in axes
    assert "POSITION" in axes["range_m"] or "position" in axes["range_m"]


def test_the_checklist_records_why_the_command_cannot_substitute_for_it():
    text = (ROOT / "docs" / "FIELD_CAPTURE_CHECKLIST.md").read_text(encoding="utf8")
    assert "att.pitch" in text
    assert "4.82" in text, "the measured spread should be quoted, not paraphrased"


def test_the_checker_still_reports_eight_axes():
    assert len(AXES) == 8