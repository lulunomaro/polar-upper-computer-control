"""No document may claim the published aim topic carries a range (goal sections 10/27).

The interface contract said /auto_aim/control_direction is the "aim point (with rotation-model lead)" and that
the observation's field `r` is converted from it.  Measured: that topic is a unit world direction (every
finite row of every archived trace is unit-norm), so a range cannot come from it -- and implementing the doc
literally would feed a constant 1.0 m, which is exactly the defect found in the replay tool the same day.

This holds the prose to the measurement so the assumption cannot creep back in a third place.
"""

from __future__ import annotations

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / "docs"


def _read(name: str) -> str:
    return (DOCS / name).read_text(encoding="utf8")


SUPERSEDED = "瞄准点（含旋转模型提前量）"


def test_the_interface_contract_no_longer_asserts_the_topic_is_an_aim_point():
    """The old wording may be QUOTED as part of the correction, but must not stand as a claim.

    A first version of this test banned the phrase outright, which failed on the correction itself: the
    section that records what the document used to say has to quote it.  The rule is therefore "at most one
    occurrence, and only in a document that marks it as superseded".
    """

    text = _read("AUTOAIM_NJUST_INTERFACE.md")
    assert "世界系单位方向" in text
    assert text.count(SUPERSEDED) <= 1, text.count(SUPERSEDED)
    if SUPERSEDED in text:
        assert "已实测确定" in text, "a quoted claim must sit next to the measurement that supersedes it"


def test_it_states_that_the_range_cannot_come_from_that_topic():
    text = _read("AUTOAIM_NJUST_INTERFACE.md")
    assert "`r` 不能" in text or "r` 不能" in text
    assert "1 m" in text          # the measured consequence of getting it wrong


def test_it_cites_the_measurement_rather_than_asserting():
    text = _read("AUTOAIM_NJUST_INTERFACE.md")
    assert "1.000±1e-3" in text or "1.000" in text
    assert "100%" in text


def test_every_document_that_mentions_the_topic_agrees_it_is_a_direction():
    """Either a doc says direction, or it says nothing about the frame -- but none may say position."""

    offenders = []
    for path in DOCS.glob("*.md"):
        text = path.read_text(encoding="utf8")
        if "control_direction" not in text and "dx,dy,dz" not in text:
            continue
        if SUPERSEDED in text and "已实测确定" not in text:
            offenders.append(path.name)          # a bare claim, with no correction next to it
    assert not offenders, offenders