"""The premises B1s design rests on, as executable checks (goal sections 1/3/25).

The design appends one channel to OBS_FIELDS.  That is only safe if nothing reads the observation by an
absolute index past the existing scalar block, and only survivable if a contract mismatch fails loudly
rather than silently.  Both were asserted by reading code in docs/B1_DESIGN_20260924.md; here they are as
tests, so a future change that breaks either assumption fails instead of quietly invalidating the design.
"""

from __future__ import annotations

import re
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.observations.builder import OBS_DIM, OBS_FIELDS                # noqa: E402


def test_the_scalar_block_is_where_the_design_thinks_it_is():
    """Fields 3..7 are read by index in deployment, so the new channel must go after them."""

    assert OBS_FIELDS[3] == "sin_armor_yaw" and OBS_FIELDS[4] == "cos_armor_yaw"
    assert OBS_FIELDS[5] == "confidence" and OBS_FIELDS[6] == "target_valid"
    assert OBS_FIELDS[7] == "measurement_age"
    assert OBS_DIM == len(OBS_FIELDS) + 4


def test_nothing_reads_the_observation_at_an_absolute_index_beyond_the_age_field():
    """Appending is safe; inserting would not be.  Scanned rather than asserted from memory."""

    offenders = []
    for path in list(ROOT.glob("deployment/*.py")) + list(ROOT.glob("scripts/*.py")):
        text = path.read_text(encoding="utf8")
        for match in re.finditer(r"obs\[(\d+)\]", text):
            if int(match.group(1)) > 7:
                offenders.append((path.name, match.group(0)))
    assert not offenders, offenders


def test_the_export_metadata_carries_the_dimension():
    """A contract change must be machine-readable, not a comment."""

    import json

    meta = json.loads((ROOT / "exports" / "actor.json").read_text(encoding="utf8"))
    assert int(meta["obs_dim"]) == OBS_DIM
    assert "action_layout" in meta


def test_a_width_mismatch_is_refused_loudly():
    """New ONNX against an old builder must raise, not quietly mis-feed the network."""

    onnx = ROOT / "exports" / "actor.onnx"
    if not onnx.exists():
        pytest.skip("no exported actor present")
    from deployment.onnx_runtime import OnnxActorRuntime

    runtime = OnnxActorRuntime(onnx)
    with pytest.raises(ValueError):
        runtime.act(np.zeros(OBS_DIM + 1, np.float32))


def test_a_sidecar_without_the_dimension_is_refused_rather_than_assumed():
    """The last B1 prerequisite: ``ActorMeta`` used to read a missing ``obs_dim`` as 21.

    B1_DESIGN_20260924 section 2 calls that out before the contract switch: a 22-wide artefact whose
    sidecar omitted the field would have been loaded as the 21-wide contract -- the width would have
    been *assumed* instead of read.  The design says to make it required, so a sidecar without it now
    fails; a complete one still loads.
    """

    import json
    import tempfile

    from deployment.onnx_runtime import ActorMeta

    with tempfile.TemporaryDirectory() as tmp:
        onnx = Path(tmp) / "actor.onnx"
        onnx.write_bytes(b"")
        sidecar = onnx.with_suffix(".json")
        sidecar.write_text(json.dumps({"hidden_size": 128}), encoding="utf8")
        with pytest.raises(ValueError):
            ActorMeta.load(onnx)
        sidecar.write_text(json.dumps({"obs_dim": OBS_DIM, "hidden_size": 128}), encoding="utf8")
        assert ActorMeta.load(onnx).obs_dim == OBS_DIM


def test_the_b1_report_quotes_the_numbers_in_the_artefact():
    """The B1 decision is read off that table, so it has to be derived from the artefact, not transcribed.

    It was transcribed once.  The tracker fix in ``2a3d5aa`` changed the task, the probe moved with it
    (20 rad/s: p90 2.232 -> 2.140; frame counts 7588/7589 -> 7605/7593) and nothing noticed for hours,
    because no test tied the report to the JSON it quotes.  This parses section 5's table cell by cell.
    """

    import json

    reports = ROOT / "evaluation" / "reports"
    data = json.loads((reports / "rate_channel_options.json").read_text(encoding="utf8"))
    text = (reports / "B1_ASSOCIATION_LIMITS_20260925.md").read_text(encoding="utf8")
    assert "reversals left ON" in data["note"], data["note"]

    rows = {}
    for line in text.splitlines():
        match = re.match(r"\|\s*\**(\d+)\**\s*\|(.+)\|\s*$", line)
        if not match:
            continue
        cells = [cell.strip().strip("*").strip() for cell in match.group(2).split("|")]
        if len(cells) == 3:
            rows[match.group(1)] = cells
    assert set(rows) == set(data["spins"]), (sorted(rows), sorted(data["spins"]))

    for spin, cells in rows.items():
        for cell, channel in zip(cells, ("naive", "lock_on", "with_id")):
            p50, _, p90 = cell.partition("/")
            measured = data["spins"][spin][channel]
            assert p50.strip().strip("*").strip() == f"{measured['abs_err_p50']:.3f}", (spin, channel, p50)
            assert p90.strip().strip("*").strip() == f"{measured['abs_err_p90']:.3f}", (spin, channel, p90)

    summary = re.search(r"p50 ([\d.]+)–([\d.]+)、p90 ≤([\d.]+)", text)
    assert summary, "the report must carry the C-channel summary line"
    moving = [data["spins"][key]["with_id"] for key in data["spins"] if key != "0"]
    p50s = [row["abs_err_p50"] for row in moving]
    assert summary.group(1) == f"{min(p50s):.3f}", summary.group(1)
    assert summary.group(2) == f"{max(p50s):.3f}", summary.group(2)
    assert summary.group(3) == f"{max(row['abs_err_p90'] for row in moving):.2f}", summary.group(3)


def test_the_reversal_tables_quote_the_lock_on_artefact():
    """Both tables of sections 1 and 2 come from ``lock_on_limits.json``, and that artefact did move.

    Re-running the probe after ``2a3d5aa`` cost the 10 rad/s row one frame (62 -> 61) because the sampler
    now points the gimbal slightly differently, which shifted three cells in the third decimal; the
    structural alias table reproduced exactly.  Every cell is compared here, with the report's U+2212
    minus normalised first, so the next shift has to be written down instead of going unnoticed.
    """

    import json

    reports = ROOT / "evaluation" / "reports"
    data = json.loads((reports / "lock_on_limits.json").read_text(encoding="utf8"))
    text = (reports / "B1_ASSOCIATION_LIMITS_20260925.md").read_text(encoding="utf8")

    def number(cell: str) -> float:
        return float(cell.replace("\u2212", "-"))

    constant, reversal = {}, {}
    for line in text.splitlines():
        if not line.startswith("|"):
            continue
        cells = [cell.strip().strip("*").strip() for cell in line.split("|")[1:-1]]
        if len(cells) != 5 or not cells[0].isdigit():
            continue
        (reversal if cells[2] in {"是", "否"} else constant)[cells[0]] = cells

    spins = data["constant_spin_flip_off"]
    assert set(constant) == set(spins), (sorted(constant), sorted(spins))
    for spin, cells in constant.items():
        row = spins[spin]
        assert number(cells[1]) == round(row["production_abs_err_p50"], 3), (spin, cells[1])
        assert number(cells[2]) == round(row["production_median"], 3), (spin, cells[2])
        assert number(cells[3]) == round(row["batch_abs_err_p50"], 3), (spin, cells[3])
        if float(spin) == 0.0:
            assert cells[4] == "—", cells[4]
        else:
            relative = row["production_abs_err_p50"] / float(spin) * 100.0
            assert cells[4] == f"{relative:.1f}%", (spin, cells[4], relative)

    rows = data["reversal"]
    assert set(reversal) == set(rows), (sorted(reversal), sorted(rows))
    for spin, cells in reversal.items():
        row = rows[spin]
        assert number(cells[1]) == round(row["step_per_frame_rad"], 3), (spin, cells[1])
        assert (cells[2] == "是") == bool(row["recovered"]), (spin, cells[2])
        assert number(cells[3]) == round(row["final_estimate"], 3), (spin, cells[3])
        assert number(cells[4]) == round(row["predicted_alias"], 3), (spin, cells[4])
