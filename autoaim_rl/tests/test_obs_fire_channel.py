"""The observation channel the robot rebuilds must carry the values training produced (goal §3).

`obs_fields` calls the fourth previous-action slot `prev_fire_logit`, but what the twin actually feeds is
what the policy decided: `GaussianBernoulli.mode()`/`sample()` put a 0/1 value there and
`HitPointAction.from_vector` passes it through.  The bridge used to write -1.0 whenever the trigger was off
*or* the safety layer blocked a requested shot -- a value the policy never saw, carrying the wrong meaning
(granted vs requested).  This is the same family as the `valid`/`confidence` defect that pushed the fire
logit from +8.8 to +0.03 (docs/OBS_CONTRACT_FIX_20260923.md).

Measured on the delivered arm: substituting +/-1 for 0/1 changes none of the twin's rows (spin 0/5/10/20:
0.668 / 0.360 / 0.371 / 0.401, identical shot counts), so this test pins the *contract*, not a score.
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

OBS_FIRE_CHANNEL = -1        # the last of the four previous-action slots


def _bridge(logit: float) -> PnpActorBridge:
    return PnpActorBridge(policy_fn=lambda obs, hidden: (np.zeros(3), logit, hidden),
                          base_lead="ring_track")


def _sample(x: float = 4.703, t: float = 0.0) -> PlateSample:
    return PlateSample(position=np.array([x, 0.0, 0.35]), armor_yaw=math.pi, confidence=1.0,
                       capture_t=t)


def test_the_previous_fire_channel_carries_the_policys_decision_as_zero_or_one():
    firing = _bridge(logit=5.0)
    assert float(firing.previous_action[OBS_FIRE_CHANNEL]) == 0.0, "reset must be the twin's zeroed row"
    fired, last = False, None
    yaw_now, pitch_now = 0.0, 0.0
    for k in range(1, 9):
        last = firing.step(0.02 * k, _sample(t=0.02 * (k - 1)), yaw_now, pitch_now)
        # the bore has to sit inside the 3 deg fire gate: feed the reference back as the gimbal state
        yaw_now, pitch_now = last.yaw_ref, last.pitch_ref
        fired = fired or bool(last.fire)
    assert fired, "the trigger should open at least once"
    # the channel carries the *request*; the 0.1 s cooldown means the last tick usually did not fire, and
    # that must not change what the policy sees
    assert float(last.obs[OBS_FIRE_CHANNEL]) == 1.0, last.obs[OBS_FIRE_CHANNEL]

    holding = _bridge(logit=-5.0)
    quiet = None
    yaw_now, pitch_now = 0.0, 0.0
    for k in range(1, 9):
        quiet = holding.step(0.02 * k, _sample(t=0.02 * (k - 1)), yaw_now, pitch_now)
        yaw_now, pitch_now = quiet.yaw_ref, quiet.pitch_ref
    assert quiet.fire is False
    assert float(quiet.obs[OBS_FIRE_CHANNEL]) == 0.0, quiet.obs[OBS_FIRE_CHANNEL]


def test_a_blocked_shot_still_reports_what_the_policy_asked_for():
    """The safety layer decides whether the shot happens; the channel reports the *request*."""

    bridge = _bridge(logit=5.0)
    yaw_now, pitch_now = 0.0, 0.0
    for k in range(1, 9):                                       # a normal run of ticks first
        cmd = bridge.step(0.02 * k, _sample(t=0.02 * (k - 1)), yaw_now, pitch_now)
        yaw_now, pitch_now = cmd.yaw_ref, cmd.pitch_ref
    # no new frame and an age past the limit: the gate holds the trigger, the request is unchanged
    blocked = bridge.step(5.0, None, 0.0, 0.0)
    assert blocked.fire is False
    assert float(blocked.obs[OBS_FIRE_CHANNEL]) == 1.0, blocked.obs[OBS_FIRE_CHANNEL]
