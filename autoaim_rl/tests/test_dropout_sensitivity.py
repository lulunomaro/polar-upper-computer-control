"""The delivered policy versus the drop-out level real hardware actually shows (goal sections 22/23/30).

The delivered arm trained at a fixed 2 % PnP dropout and the section 22 table measured 10 %, while the
archived real capture shows 17.9 % of output ticks with no usable target.  These pin the measured curve so
the claim "it degrades gracefully and stays inside the section 23 budget" cannot drift: monotone, no cliff,
and the measured level inside the 35 % relative budget.

Data: evaluation/reports/eval_dropout_{0.02,0.1,0.179,0.28}.json, produced by
scripts/eval_checkpoint.py --dropout_p <level> (3 seeds x 128 envs x 200 steps x 5 spin rows).
"""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "evaluation" / "reports"
LEVELS = (0.02, 0.1, 0.179, 0.28)


def _hits(level: float) -> tuple[float, float]:
    path = REPORTS / ("eval_dropout_%g.json" % level)
    report = json.loads(path.read_text(encoding="utf8"))
    rows = report["ablation_delta_zero"]
    policy = sum(v["policy"]["hits_per_episode"] for v in rows.values())
    base = sum(v["policy_zero_delta"]["hits_per_episode"] for v in rows.values())
    return policy, base


def test_the_trained_level_is_the_reference():
    trained, base = _hits(0.02)
    assert abs(trained - 25.61) < 0.05, trained
    assert base > trained      # the action head is a net liability in distribution, as documented


def test_degradation_is_monotone_with_dropout():
    hits = [_hits(level)[0] for level in LEVELS]
    assert all(b < a for a, b in zip(hits, hits[1:])), hits


def test_the_measured_real_level_stays_inside_the_section_23_budget():
    """17.9 % is what the archived capture measured; the gate allows a 35 % relative drop."""

    trained = _hits(0.02)[0]
    at_real = _hits(0.179)[0]
    drop = (trained - at_real) / trained
    assert 0.10 < drop < 0.35, drop
    assert 20.0 < at_real < 23.0, at_real


def test_the_head_liability_shrinks_as_dropout_grows():
    """The correction hurts most where the measurement is freshest -- same pattern as the static row."""

    heads = [_hits(level)[0] - _hits(level)[1] for level in LEVELS]
    assert all(b > a for a, b in zip(heads, heads[1:])), heads
    assert heads[0] < -0.5 and heads[-1] > -0.1, heads