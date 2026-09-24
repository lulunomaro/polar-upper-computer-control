"""The real archive -> DR proposal chain must run end to end and keep its numbers (goal section 30).

Covers the two-link path added for the 2026-09-24 archive: scripts/adapt_real_archive.py turns one trial
directory (per-topic CSVs sharing a bag clock) into the event schema, and
scripts/calibrate_dr_from_log.py turns that into a proposal.  Measured on
autoaim_20260924_10px_kp18_22: 3836 usable detections, 4671 command samples, 0 shot events, a dropout
rate of 17.9 % in 23 bursts (mean 36 frames), and a camera cadence median of 9.996 ms.

The chain is pinned because each link has a specific honesty requirement: the adapter must NOT invent a
t_capture (the archive has no calibrated exposure time, so the latency axis must come back empty) and must
not invent shot rows (that capture ran with the fire control node stopped).
"""

from __future__ import annotations

import csv
import math
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT.parent
TRIAL = REPO / "build_artifacts" / "autoaim_20260924_10px_kp18_22"


def _python():
    return sys.executable


def _run_chain(tmp_path):
    events = tmp_path / "events.csv"
    report = tmp_path / "proposal.json"
    subprocess.run([_python(), str(ROOT / "scripts" / "adapt_real_archive.py"),
                    "--trial", str(TRIAL), "--out", str(events)],
                   check=True, capture_output=True, text=True)
    subprocess.run([_python(), str(ROOT / "scripts" / "calibrate_dr_from_log.py"),
                    "--log", str(events), "--out", str(report)],
                   check=True, capture_output=True, text=True)
    import json

    return list(csv.DictReader(events.open(encoding="utf8"))), json.loads(report.read_text(encoding="utf8"))


def test_the_adaptor_emits_frames_and_commands_but_no_shots(tmp_path):
    rows, _ = _run_chain(tmp_path)
    kinds = {r["kind"] for r in rows}
    assert kinds == {"frame", "cmd"}, kinds
    frames = [r for r in rows if r["kind"] == "frame"]
    assert len(frames) > 3000
    # no fabricated capture time: the latency axis must stay empty rather than read zero
    assert all(r["t_capture"] == "" for r in frames)


def test_measured_dropout_lands_where_this_capture_lands(tmp_path):
    _, report = _run_chain(tmp_path)
    dropout = report["measured"]["dropout"]
    assert dropout["n"] > 4000
    assert 0.10 < dropout["rate"] < 0.25, dropout["rate"]
    assert dropout["burst_frames"]["n"] > 10


def test_the_adapter_reports_the_capture_cadence(tmp_path):
    _, report = _run_chain(tmp_path)
    period = report["measured"]["camera_period_s"]["median"]
    assert 0.005 < period < 0.02, period


def test_the_proposal_now_shows_the_current_config_value(tmp_path):
    """The mapping table must name keys the yaml actually declares, or 'current' is always empty."""

    _, report = _run_chain(tmp_path)
    rows = report["proposal"]
    assert rows, "the archive should produce at least the dropout proposal"
    for row in rows:
        assert row["current"], "current value empty for " + row["config"]
        assert row["config"].split(".")[0] in ("perception", "camera", "dynamics", "command_path",
                                               "extrinsics", "target", "estimator", "shooter",
                                               "feedback", "spec_only_not_wired", "twin_closed_loop")