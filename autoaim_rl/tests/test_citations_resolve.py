"""Every evidence file the conformance index cites has to exist.

The index is what a reader follows to check a claim; a citation to a renamed or deleted artefact sends
them nowhere, and this repository has already renamed and moved artefacts several times (the shape-axis
report, the damping files, the bundle manifest).  Checked 2026-09-25: 67 path citations and 30 bare
filenames all resolve -- the single exception is ``capture.json``, which the field-capture checklist asks
the operator to *produce*, so it is allowed to be absent and is listed as such rather than hidden.
"""

from __future__ import annotations

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DOC = ROOT / "docs" / "GOAL_CONFORMANCE.md"
# files the index asks somebody to produce, which therefore may not exist yet
TO_BE_PRODUCED = {"capture.json"}
_PREFIXED = re.compile(r"`((?:docs|evaluation|scripts|configs|tests|deployment|common|gimbal_lab|"
                       r"sim2sim_mujoco|sim2real|isaac|ballistic|control|policies|nuc_bringup|logs)/"
                       r"[A-Za-z0-9_./\-]+)`")
_BARE = re.compile(r"`([A-Za-z0-9_\-]+\.(?:md|json|jsonl|yaml|py|onnx|pt|csv))`")


def _index() -> dict[str, int]:
    names: dict[str, int] = {}
    for path in ROOT.rglob("*"):
        if path.is_file() and ".git" not in path.parts:
            names[path.name] = names.get(path.name, 0) + 1
    return names


def test_prefixed_citations_point_at_real_paths():
    text = DOC.read_text(encoding="utf8")
    missing = sorted({m.group(1) for m in _PREFIXED.finditer(text) if not (ROOT / m.group(1)).exists()})
    assert not missing, "the index cites paths that do not exist: " + ", ".join(missing)


def test_bare_filenames_resolve_somewhere_in_the_repository():
    text = DOC.read_text(encoding="utf8")
    index = _index()
    missing = sorted({m.group(1) for m in _BARE.finditer(text)
                      if m.group(1) not in index and m.group(1) not in TO_BE_PRODUCED})
    assert not missing, "the index cites files that exist nowhere: " + ", ".join(missing)


def test_the_allow_list_stays_honest():
    """An entry here means "the document asks someone to produce it", so it has to be asked for there."""

    text = DOC.read_text(encoding="utf8")
    for name in TO_BE_PRODUCED:
        assert name in text, name
        assert "FIELD_CAPTURE_CHECKLIST" in text, "the producers' checklist has to be named too"
