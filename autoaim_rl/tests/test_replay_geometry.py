"""The replay must not feed a unit direction where the model expects metres (goal sections 10/27).

The archived traces carry `dx,dy,dz` and the tool documented it as the bridge's aim point relative to the
robot.  Measured: every finite row of every archived trace is unit-norm (|d| = 1.000 within 1e-3, 100 %), so
there is no range in the file at all.  Feeding it as a position told the policy the target was 1 m away
regardless of the truth, which is why an earlier replay reported geometry that made no sense.

The tool now detects that case, refuses by default, and records `geometry: direction_only` plus a warning
when the caller overrides with --allow-direction-only, so a derived artefact cannot be read as a policy
evaluation.
"""

from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT.parent
ARCHIVE = REPO / "build_artifacts"
if str(ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(ROOT / "scripts"))

from replay_real_trace import geometry_warning, read_trace               # noqa: E402


def test_the_archived_traces_are_detected_as_unit_directions():
    """Read fully, as the tool does by default: detection needs at least some finite rows to judge.

    (A first version of this test capped the read at 3000 rows and failed on aa_trace2.csv, whose opening
    3000 rows happen to contain no finite dx,dy,dz at all -- the tool was right to return "no evidence",
    the test was wrong to demand a verdict from an empty sample.)
    """

    traces = sorted(ARCHIVE.glob("aa_trace*.csv"))
    assert traces, "the archive should still be present"
    judged = 0
    for trace in traces:
        rows = read_trace(trace)
        finite = [r for r in rows if all(math.isfinite(r[k]) for k in ("dx", "dy", "dz"))]
        if len(finite) < 100:
            continue                      # nothing to judge, and nothing to misinterpret either
        assert geometry_warning(rows), f"{trace.name} should be flagged as a unit direction"
        judged += 1
    assert judged >= 3, judged


def test_a_real_position_stream_is_not_flagged(tmp_path):
    path = tmp_path / "positions.csv"
    rows = [{"t": i * 0.01, "yaw": 0.0, "pitch": 0.0, "yaw_vel": 0.0, "ref_yaw": 0.0,
             "ref_pitch": 0.0, "dx": 5.0 + 0.01 * i, "dy": 0.3, "dz": 0.35, "ctrl": 1.0,
             "out_active": 1.0, "err": 0.0} for i in range(50)]
    with path.open("w", encoding="utf8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    assert geometry_warning(read_trace(path)) is None


def test_the_written_artefact_declares_its_geometry():
    payload = json.loads((ROOT / "evaluation" / "reports" / "real_trace_replay.json")
                         .read_text(encoding="utf8"))
    row = payload[0] if isinstance(payload, list) else payload
    assert row["geometry"] == "direction_only"
    # 2026-09-25: the bridge's position-sanity guard refuses the stream outright, so the artefact records a
    # refusal with no policy numbers instead of a nominal-1 m run that could be misread as an evaluation
    assert row["replay"] == "refused" and row["policy_numbers"] is None
    assert "unit DIRECTIONS" in row["refusal"]
    assert "FIELD_CAPTURE_CHECKLIST" in row["geometry_note"]


def test_the_tool_refuses_by_default_rather_than_pretending():
    source = (ROOT / "scripts" / "replay_real_trace.py").read_text(encoding="utf8")
    assert "allow_direction_only" in source
    assert "raise SystemExit" in source
