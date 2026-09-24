"""A translation curriculum does not fix the translation weakness -- and it costs the static row (goal 9/19).

The first hypothesis for the translation rows was "the delivered arm never trained on a moving target":
--motion_curriculum is a store_true flag and the v47 queue did not pass it, while the v48 queue did, so v48
is the control experiment.  Measured on the same protocol (3 seeds x 128 envs x 200 steps x 5 spin rows):

    v47 (no motion curriculum)   static 25.61 (base 26.21)   cv 6.17 (base 8.28)
    v48_s7 (motion curriculum)   static 19.98 (base 26.11)   cv 6.02 (base 8.22)

Translation did not move (6.02 against 6.17) while the static row lost 22 % and its action-head
contribution went from -0.59 to -6.13.  So coverage is disproven as the mechanism, which is why the
retrain plan withdrew that item and moved the fix under the observation-channel work instead.
"""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "evaluation" / "reports"


def _totals(arm: str, motion: str) -> tuple[float, float]:
    report = json.loads((REPORTS / ("armcmp_%s_%s.json" % (arm, motion))).read_text(encoding="utf8"))
    rows = report["ablation_delta_zero"]
    policy = sum(v["policy"]["hits_per_episode"] for v in rows.values())
    base = sum(v["policy_zero_delta"]["hits_per_episode"] for v in rows.values())
    return policy, base


def test_the_delivered_arm_is_strong_on_static_and_weak_on_translation():
    static, static_base = _totals("best_actor", "static")
    moving, moving_base = _totals("best_actor", "cv")
    assert abs(static - 25.61) < 0.05, static
    assert moving < 0.35 * static, (moving, static)
    assert moving_base > moving          # the head is a liability on translation


def test_the_motion_curriculum_arm_is_the_control_for_that_hypothesis():
    """It trained on translation and still does not beat the arm that never did."""

    moving, moving_base = _totals("best_actor_v48_motion_warm_s7", "cv")
    delivered, delivered_base = _totals("best_actor", "cv")
    assert abs(moving - delivered) < 0.5, (moving, delivered)
    assert abs(moving_base - delivered_base) < 0.5, (moving_base, delivered_base)


def test_the_motion_curriculum_arm_pays_for_it_on_static():
    static, _ = _totals("best_actor_v48_motion_warm_s7", "static")
    delivered, _ = _totals("best_actor", "static")
    assert static < delivered - 3.0, (static, delivered)