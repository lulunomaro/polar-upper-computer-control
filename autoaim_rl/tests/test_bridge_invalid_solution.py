"""An invalid ballistic solution must hold the gimbal, not command pitch = 0 (goal §24's fallback).

``BallisticSolver`` refuses geometries outside its envelope (``min_range_m = 0.30``,
``max_range_m = 20``, ``max_pitch_rad = 1.20``) and returns ``yaw`` with ``pitch = 0.0``.  The bridge used
to publish that refused pair, and nothing downstream inspects ``reason`` -- ``deployment/autoaim_loop.py``
only logs it -- so a target closer than 30 cm would have commanded the gimbal to horizontal.  The fire side
was already safe (``SafetyWrapper.filter_fire`` explicitly rejects a non-finite aim error).

Measured 2026-09-26: 1.7 % of the twin's training env-steps sit inside 0.30 m -- 5.4 % in the point-blank
bucket and 7.9 % in the near bucket -- so the robot does meet this regime.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from deployment.pnp_bridge import PlateSample, PnpActorBridge                # noqa: E402


def _plate(x: float, capture_t: float) -> PlateSample:
    return PlateSample(position=np.array([x, 0.0, 0.35]), armor_yaw=math.pi, confidence=1.0,
                       capture_t=capture_t)


def test_an_invalid_solution_holds_the_last_aim_and_disables_the_trigger():
    bridge = PnpActorBridge(policy_fn=lambda obs, hidden: (np.zeros(3), 5.0, hidden),
                            base_lead="ring_track")
    first = bridge.step(0.02, _plate(4.703, 0.0), 0.0, 0.0)
    assert first.reason == "ok", first.reason
    assert first.tracking is True

    # 0.20 m is inside the solver's minimum range: no aim exists, so the command must hold the last one
    second = bridge.step(0.07, _plate(0.20, 0.05), 0.0, 0.0)
    assert second.reason != "ok", second.reason
    assert (second.yaw_ref, second.pitch_ref) == (first.yaw_ref, first.pitch_ref)
    assert second.fire is False
    assert second.pitch_ref != 0.0, "the refused solution's pitch=0.0 must not leak out"

    # a valid geometry afterwards moves again (the hold is a fallback, not a latch)
    third = bridge.step(0.12, _plate(4.703, 0.10), 0.0, 0.0)
    assert third.reason == "ok"
