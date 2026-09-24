"""No scalar correction scale can fix the weak rows (goal sections 14/19) -- pinned so it stays true.

The delivered policy loses to its own Delta=0 reference on the static and translation rows while winning on
the spin rows, and a previous probe found the head regime-blind (mean |delta| 0.159 stationary against
0.158 at 10 rad/s).  probe_correction_scale.py multiplies the emitted correction by k and shows the two
regimes want opposite things: static/translation peak at k = 0 (monotone), spin peaks at k = 0.75.  That
is why the retrain plan sequences the observation channel (B1) before the curriculum work (A3) -- regime
gating needs a usable rotation channel, and no reward price substitutes for one.
"""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORT = ROOT / "evaluation" / "reports" / "correction_scale_probe.json"
SCALES = ("0.0", "0.25", "0.5", "0.75", "1.0")


def _row(label: str) -> dict:
    return json.loads(REPORT.read_text(encoding="utf8"))["rows"][label]["hits_per_episode"]


def test_the_static_and_translation_rows_are_monotone_in_the_correction():
    for label in ("far static 8 m", "translation 1 m/s", "near static 3 m"):
        hits = _row(label)
        values = [hits[k] for k in SCALES]
        assert all(b <= a + 1e-9 for a, b in zip(values, values[1:])), (label, values)
        assert values[0] > values[-1], (label, values)


def test_even_a_quarter_correction_costs_on_translation():
    """Not a magnitude problem: k = 0.25 is a quarter of the delivered correction and still loses 28 %."""

    hits = _row("translation 1 m/s")
    assert hits["0.0"] / hits["0.25"] > 1.2, hits


def test_the_spin_row_prefers_a_smaller_correction_than_the_actor_emits():
    hits = _row("spin 10 rad/s")
    best = max(SCALES, key=lambda k: hits[k])
    assert best == "0.75", hits
    assert hits["0.75"] > hits["1.0"]


def test_the_rows_point_opposite_ways_so_no_scalar_price_fixes_them():
    weak = max(SCALES, key=lambda k: _row("translation 1 m/s")[k])
    strong = max(SCALES, key=lambda k: _row("spin 10 rad/s")[k])
    assert weak == "0.0" and strong == "0.75"