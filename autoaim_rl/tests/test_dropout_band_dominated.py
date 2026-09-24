"""Dropout-band training is strictly dominated by not doing it (goal sections 12/13).

v42 is the delivered recipe plus --dropout_p_max 0.10 (a per-environment dropout rate drawn from
[0.02, 0.10] at every reset), i.e. exactly the intervention the retrain plan wanted to widen further.  The
original report compared v42's band row against a *different* arm on the *clean* distribution; the decisive
comparison -- the delivered arm scored on v42's own band -- was missing and is pinned here:

    arm                                @ clean 2 %   @ band [2 %, 10 %]
    v42 (trained WITH the band)           24.54            21.16
    delivered (trained at fixed 2 %)      25.61            24.62

The band-trained arm is worse in both conditions and 3.46 hits/episode worse at the distribution it trained
for, so widening the band is not a trade-off to weigh but a dominated intervention.  Its action head is also
about 2 hits/ep more harmful in both conditions (-2.69/-2.59 against -0.59/-0.37).
"""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "evaluation" / "reports"


def _totals(name: str) -> tuple[float, float]:
    report = json.loads((REPORTS / name).read_text(encoding="utf8"))
    rows = report["ablation_delta_zero"]
    policy = sum(v["policy"]["hits_per_episode"] for v in rows.values())
    base = sum(v["policy_zero_delta"]["hits_per_episode"] for v in rows.values())
    return policy, base


def test_the_band_trained_arm_loses_at_its_own_training_distribution():
    v42_band, _ = _totals("eval_v42_dropband_s7_band.json")
    delivered_band, _ = _totals("armcmp_best_actor_dropband010.json")
    assert abs(v42_band - 21.16) < 0.05, v42_band
    assert delivered_band - v42_band > 3.0, (delivered_band, v42_band)


def test_it_also_loses_on_the_clean_distribution():
    v42_clean, _ = _totals("eval_v42_dropband_s7.json")
    delivered_clean, _ = _totals("eval_best_actor.json")
    assert v42_clean < delivered_clean, (v42_clean, delivered_clean)


def test_its_action_head_is_the_more_harmful_one():
    v42_clean, v42_base = _totals("eval_v42_dropband_s7.json")
    delivered_clean, delivered_base = _totals("eval_best_actor.json")
    assert v42_clean - v42_base < -2.0, (v42_clean, v42_base)
    assert delivered_clean - delivered_base > -1.0, (delivered_clean, delivered_base)


def test_the_delivered_arm_loses_what_the_curve_says_it_loses_under_load():
    """Cross-check against the fixed-level sweep: the band sits between 2 % and 10 %, so the loss must
    sit between the two measured points rather than contradicting them."""

    clean, _ = _totals("eval_best_actor.json")
    band, _ = _totals("armcmp_best_actor_dropband010.json")
    at_ten, _ = _totals("eval_dropout_0.1.json")
    assert at_ten < band < clean, (at_ten, band, clean)