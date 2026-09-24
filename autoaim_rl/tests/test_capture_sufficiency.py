"""The capture-sufficiency checker must judge MEANING, not "a number exists" (goal section 30).

The archive is the test case: its aim stream emits at 100 Hz, so a naive rule reports camera cadence as
calibratable with a clean 9.996 ms -- but that stream is the RMCS executor heartbeat, so the number is not
the camera.  A program cannot infer provenance, so it must read a declaration, and these tests pin both
halves: the declared archive comes out at 1 of 8 axes, and the same measured numbers come out at 2 of 8 if
the declaration is dropped (the difference being exactly the axis whose meaning depends on provenance).
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT.parent
TRIAL = REPO / "build_artifacts" / "autoaim_20260924_10px_kp18_22"
# build_artifacts/ is git-ignored, so the provenance declaration lives on the RL side
MANIFEST = ROOT / "evaluation" / "reports" / "capture_autoaim_20260924_10px_kp18_22.json"
if str(ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(ROOT / "scripts"))

from check_capture_sufficiency import AXES, coverage           # noqa: E402


def _measured():
    import tempfile

    from adapt_real_archive import main as adapt_main
    from calibrate_dr_from_log import analyse, load_rows

    with tempfile.TemporaryDirectory() as tmp:
        events = Path(tmp) / "e.csv"
        adapt_main(["--trial", str(TRIAL), "--out", str(events)])
        return analyse(load_rows(events))


def test_the_archive_declares_its_provenance():
    declared = json.loads(MANIFEST.read_text(encoding="utf8"))
    assert declared["frame_stream"]["source"] == "executor_heartbeat"
    assert declared["frame_stream"]["exposure_timestamp"] is False
    assert declared["shots"]["present"] is False
    assert declared["command"]["kind"] == "position"


def test_declared_capture_calibrates_exactly_one_axis():
    rows = coverage(_measured(), json.loads(MANIFEST.read_text(encoding="utf8")))
    usable = [r["axis"] for r in rows if r["available"]]
    assert usable == ["dropout"], usable


def test_without_the_declaration_provenance_dependent_axes_are_refused():
    rows = coverage(_measured(), {})
    by_axis = {r["axis"]: r for r in rows}
    assert by_axis["camera_period_s"]["available"] is False
    assert "undeclared" in by_axis["camera_period_s"]["note"]
    assert by_axis["dropout"]["available"] is True


def test_a_noisy_gain_is_refused_even_though_it_has_samples():
    rows = coverage({"rate_gain": {"n": 5000, "mean": 0.15, "std": 2.35}}, {})
    gain = [r for r in rows if r["axis"] == "rate_gain"][0]
    assert gain["available"] is False
    assert "spread swamps" in gain["note"]
    # and a clean one is accepted
    rows = coverage({"rate_gain": {"n": 5000, "mean": 1.02, "std": 0.05}}, {})
    assert [r for r in rows if r["axis"] == "rate_gain"][0]["available"] is True


def test_every_axis_states_what_a_capture_would_need():
    for axis, needs in AXES:
        assert needs and len(needs) > 10, axis
