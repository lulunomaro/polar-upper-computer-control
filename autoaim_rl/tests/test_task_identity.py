"""A checkpoint has to say which task it was trained on, and evaluation has to believe it (goal 0.15).

Measured 2026-09-25: the delivered checkpoint carried only PPO hyper-parameters, so nothing in the file said
the actor corrects a `ring_track` base.  The section 22 table, the eval bundle and the difference report were
all scored on the `ring` base at one point -- a silent, plausible-looking mistake worth hours of wrong
conclusions.  `PPO.save` now records the environment configuration and the evaluation entry points refuse a
base that disagrees with it; a pre-change file warns instead of refusing, so archived arms stay evaluable.
"""

from __future__ import annotations

import io
from pathlib import Path
import sys

import pytest
import torch

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.task_identity import task_of, verify_task                    # noqa: E402


def test_a_matching_base_is_verified():
    stream = io.StringIO()
    assert verify_task({"task": {"base_lead": "ring_track"}}, "ring_track", stream=stream) is True
    assert "matches" in stream.getvalue()


def test_a_mismatched_base_is_refused_rather_than_scored():
    with pytest.raises(SystemExit) as excinfo:
        verify_task({"task": {"base_lead": "ring_track"}}, "ring")
    assert "different task" in str(excinfo.value)


def test_a_legacy_checkpoint_warns_and_stays_evaluable():
    stream = io.StringIO()
    assert verify_task({}, "ring_track", stream=stream) is False
    assert "cannot be verified" in stream.getvalue()
    assert task_of({}) is None


def test_the_delivered_checkpoint_is_at_least_readable_and_honestly_legacy():
    payload = torch.load(ROOT / "checkpoints" / "best_actor.pt", map_location="cpu", weights_only=False)
    stream = io.StringIO()
    verified = verify_task(payload, "ring_track", stream=stream)
    if verified:
        assert payload["task"]["base_lead"] == "ring_track"
    else:
        # the delivered file predates the guard; the fallback evidence is the eval bundle's scored_with
        assert "cannot be verified" in stream.getvalue()
