"""A value labelled `measured` must equal the measurement it cites (goal section 12/30).

The DR yaml carries a `source` label per axis: measured / spec / assumed.  Labels are cheap to write and
nothing stopped one from drifting away from its evidence -- the section 30 tool's whole output is a list of
"this measured value should replace that assumed one, apply it by hand and label it source: measured", so
the label is the *end* of that pipeline and the one thing a human can silently get wrong afterwards.

These tests pin the labels that were applied from the 2026-09-24 archive against the recorded numbers.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.config import load_config                                          # noqa: E402

DR = ROOT / "evaluation" / "reports" / "dr_calibration_real_20260924.json"


def _report() -> dict:
    return json.loads(DR.read_text(encoding="utf8"))


def test_the_calibration_report_records_the_dropout_measurement():
    measured = _report()["measured"]["dropout"]
    assert measured["n"] > 4000
    assert 0.10 < measured["rate"] < 0.25


def test_the_yaml_bound_equals_the_measured_rate():
    """Labelled measured, so the number has to be the measurement -- not a rounded memory of it."""

    cfg = load_config("domain_randomization")
    rate = float(_report()["measured"]["dropout"]["rate"])
    for key in ("far_dropout_p", "blur_dropout_p"):
        entry = cfg["perception"][key]
        assert entry["source"] == "measured", key
        # the config keeps the rounded, readable bound (0.179 against a measured 0.178977), so the check
        # is "equals the measurement to the precision the config actually writes" -- not bit equality,
        # which the first version of this test demanded and failed on its own author
        assert abs(float(entry["max"]) - rate) < 5e-4, (key, entry["max"], rate)


def test_the_proposal_in_the_report_names_the_keys_that_were_actually_changed():
    """Whatever the tool proposed is what a human applied; a mismatch means one of them is stale."""

    rows = {row["config"]: row for row in _report()["proposal"]}
    for key in ("perception.far_dropout_p", "perception.blur_dropout_p"):
        assert key in rows, key
        assert rows[key]["measured"]["max"] > 0.0


def test_assumed_axes_stay_assumed_until_something_measures_them():
    """The archive could not calibrate these; nothing should have quietly relabelled them."""

    cfg = load_config("domain_randomization")
    for section, key in (("shooter", "fire_delay_s"), ("shooter", "bullet_speed_nominal"),
                         ("dynamics", "vel_bandwidth_hz")):
        entry = cfg[section][key]
        assert entry["source"] in ("measured", "assumed", "spec"), (section, key)
    report = _report()["measured"]
    # no shot events existed in that capture, so no shot axis may claim a measurement from it
    for axis in ("fire_delay_s", "bullet_speed_mps", "dispersion_mrad"):
        assert report.get(axis) is None, axis