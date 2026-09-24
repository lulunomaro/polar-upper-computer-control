"""A unit-direction stream must not reach the actor as a metric position (goal sections 10/27).

`track_to_sample` derives the observation confidence from `1 - |position| / 12`, so the deployment contract
assumes the NUC pipeline hands over metric positions.  If a pipeline forwards the RMCS control_direction (a
normalised world direction) instead, every sample lands at |p| ~ 1 and the actor is told the target is 1 m
away regardless of the truth -- the same defect the offline replay had.

One sample cannot discriminate (a real target at ~1 m has |p| ~ 1), so the guard is distributional: over a
window a metric range varies while a direction sits at exactly 1.000.  It lives at the bridge entry point so
any caller is covered, not just the one that exists today.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from deployment.pnp_bridge import PositionSanity                     # noqa: E402


def test_a_unit_direction_stream_is_caught():
    guard = PositionSanity()
    with pytest.raises(ValueError) as err:
        for _ in range(guard.window):
            guard.observe(np.array([0.6, 0.8, 0.0]))          # |p| = 1 exactly, every frame
    assert "unit DIRECTIONS" in str(err.value)


def test_a_metric_range_stream_passes():
    guard = PositionSanity()
    rng = np.random.default_rng(0)
    for _ in range(4 * guard.window):
        r = 5.0 + rng.normal(0.0, 0.3)                        # a real target varies in range
        guard.observe(np.array([r, 0.4, 0.35]))


def test_a_target_near_one_metre_but_not_exactly_is_not_flagged():
    """The discriminating quantity is being exactly 1.000, not being close to 1: a 1 m target must pass."""

    guard = PositionSanity()
    rng = np.random.default_rng(1)
    for _ in range(4 * guard.window):
        r = 1.0 + rng.normal(0.0, 0.02)
        guard.observe(np.array([r, 0.02, 0.01]))


def test_the_guard_is_applied_at_the_bridge_entry_point():
    source = (ROOT / "deployment" / "pnp_bridge.py").read_text(encoding="utf8")
    assert "self.position_sanity.observe(sample.position)" in source