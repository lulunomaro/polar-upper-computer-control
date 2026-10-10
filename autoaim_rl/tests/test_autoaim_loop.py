"""The robot-side control loop: when it moves, when it holds, and when the trigger may open.

This is the logic the rclpy node wraps.  The NUC node kept it inline, so none of it could be checked off
the robot -- and the failure that mattered there (a frozen measurement being chased across the map) is a
timing bug, i.e. exactly the kind of thing a test can pin.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from deployment.autoaim_loop import AutoAimLoop                        # noqa: E402
from deployment.njust_frame import AIM_POINTS, N_STATE, NjustFrame     # noqa: E402
from deployment.pnp_bridge import PnpActorBridge                       # noqa: E402

RING_R = 0.3205


def _bridge():
    return PnpActorBridge(policy_fn=lambda obs, hidden: (np.zeros(3), 1.0, hidden),
                          base_lead="ring_track")


def _ring_frame(distance: float, capture_t: float, y: float = 0.0) -> NjustFrame:
    """A ring whose centre is ``distance`` ahead (+x, optionally offset in y) with a plate facing the muzzle."""

    centre = np.array([distance, y, 0.0])
    state = np.zeros(N_STATE)
    state[:3] = centre
    points = []
    for k in range(AIM_POINTS):
        angle = math.pi + k * math.pi / 2.0
        points.append([centre[0] + RING_R * math.cos(angle), centre[1] + RING_R * math.sin(angle),
                       centre[2]])
    return NjustFrame(state=state, points=np.asarray(points), control=True, shoot=True,
                      capture_t=capture_t)


def test_a_stale_feed_holds_the_reference_and_never_fires():
    loop = AutoAimLoop(_bridge())
    loop.on_gimbal(0.0, 0.0, 0.0)
    for tick in range(1, 40):
        loop.on_gimbal(tick * 0.01, 0.0, 0.0)  # isolate the feed watchdog
        command = loop.tick(tick * 0.01)
        assert command.reason == "stale_feed"
        assert command.fire is False
        assert (command.yaw_ref, command.pitch_ref) == (0.0, 0.0)
    assert loop.holds == 39


def test_the_reference_is_velocity_and_acceleration_limited():
    loop = AutoAimLoop(_bridge(), max_yaw_velocity=0.5, max_pitch_velocity=0.5,
                       max_yaw_accel=5.0, max_pitch_accel=5.0)
    loop.on_gimbal(0.0, 0.0, 0.0)
    loop.on_frame(_ring_frame(4.0, 0.0))
    previous = (0.0, 0.0)
    previous_rate = 0.0
    for tick in range(1, 60):
        loop.on_frame(_ring_frame(4.0, tick * 0.01))          # a fresh frame every tick
        loop.on_gimbal(tick * 0.01, 0.0, 0.0)
        command = loop.tick(tick * 0.01)
        assert abs(command.yaw_ref - previous[0]) <= 0.5 * 0.01 + 1e-9
        rate = (command.yaw_ref - previous[0]) / 0.01
        assert abs(rate - previous_rate) <= 5.0 * 0.01 + 1e-9
        previous, previous_rate = (command.yaw_ref, command.pitch_ref), rate


def test_the_loop_tracks_the_aim_point_and_only_then_allows_fire():
    """Closed loop: the gimbal follows the published reference, one tick of lag, like the PID does."""

    loop = AutoAimLoop(_bridge())
    loop.on_gimbal(0.0, 0.0, 0.0)
    yaw = pitch = 0.0
    fired = False
    for tick in range(1, 400):
        t = tick * 0.01
        if tick % 3 == 0:                      # 30 Hz frames on a 100 Hz loop
            loop.on_frame(_ring_frame(4.0, t))
        loop.on_gimbal(t, yaw, pitch)
        command = loop.tick(t)
        yaw, pitch = command.yaw_ref, command.pitch_ref      # one tick of lag, like the PID
        fired = fired or command.fire
    assert abs(yaw) < math.radians(2.0), f"yaw should settle on the target, got {math.degrees(yaw):.2f} deg"
    # The superelevation the shot needs is built from the *bullet's* flight time, range / speed -- the
    # vision latency is not part of the ballistics (it is part of the lead, which ``build_obs`` computes
    # separately in the Isaac line).  Measured while writing this test: the bridge reports
    # flight_time 0.1472 s = 3.6795 / 25 and pitch_ref 1.655 deg = atan(0.5 g t^2 / r), i.e. the two
    # agree; a "fix" that adds the latency here would overshoot the plate.
    rng = 4.0 - RING_R
    flight = rng / 25.0
    expected = math.atan2(0.5 * 9.81 * flight ** 2, rng)
    assert abs(pitch - expected) < math.radians(0.3), (math.degrees(pitch), math.degrees(expected))
    assert fired, "a locked, aligned target must be allowed to fire"


def test_nonfinite_gimbal_state_or_a_halt_holds():
    loop = AutoAimLoop(_bridge())
    loop.on_frame(_ring_frame(4.0, 0.0))
    loop.on_gimbal(0.0, float("nan"), 0.0)
    assert loop.tick(0.0).reason == "nonfinite_gimbal_state"
    loop.on_gimbal(0.0, 0.0, 0.0)
    loop.halt()
    command = loop.tick(0.01)
    assert command.reason == "halted" and command.fire is False
    loop.resume()
    assert loop.tick(0.02).reason == "stale_feed", "resuming does not resurrect an old frame"


def test_an_unlocked_or_out_of_range_frame_produces_no_sample():
    loop = AutoAimLoop(_bridge())
    loop.on_gimbal(0.0, 0.0, 0.0)
    assert loop.on_frame(_ring_frame(4.0, 0.0)) is True
    assert loop.on_frame(_ring_frame(40.0, 0.01)) is False     # beyond the trained range
    assert loop.tick(0.02).reason == "stale_feed"

def test_the_wrapper_owns_the_reference_limits_and_the_joint_range(tmp_path):
    """Goal §24's limits have one implementation now, and the joint range is part of it.

    Before 2026-09-26 the loop ramped with its own copy (`_limit`, numbers from constructor defaults, so
    editing `configs/deployment.yaml` changed nothing) and never clamped the absolute travel -- only the
    firmware would have caught an out-of-range pitch.  Here the wrapper is given a deliberately narrow
    travel, which the loop's old defaults knew nothing about.
    """

    from deployment.safety import SafetyLimits, SafetyWrapper

    limits = SafetyLimits(yaw_limits_rad=(-0.05, 0.05), pitch_limits_rad=(-0.02, 0.02))
    bridge = PnpActorBridge(policy_fn=lambda obs, hidden: (np.zeros(3), 1.0, hidden),
                            base_lead="ring_track", safety=SafetyWrapper(limits=limits))
    loop = AutoAimLoop(bridge)
    loop.on_gimbal(0.0, 0.0, 0.0)
    for k in range(1, 60):
        loop.on_frame(_ring_frame(4.703, k * 0.01))
        command = loop.tick(k * 0.01)
        assert -0.05 - 1e-9 <= command.yaw_ref <= 0.05 + 1e-9, command.yaw_ref
        assert -0.02 - 1e-9 <= command.pitch_ref <= 0.02 + 1e-9, command.pitch_ref


def test_a_hold_stops_the_ramp_instead_of_resuming_at_speed():
    loop = AutoAimLoop(_bridge())
    loop.on_gimbal(0.0, 0.0, 0.0)
    for k in range(1, 12):                                   # build up some reference speed
        loop.on_frame(_ring_frame(4.703, k * 0.01, y=1.0))    # off-axis: the yaw reference moves
        loop.tick(k * 0.01)
    rate_before = float(loop.bridge.safety.state.yaw_rate)
    assert abs(rate_before) > 0.0
    loop.on_gimbal(2.0, 0.0, 0.0)  # fresh state; only the geometry is stale
    held = loop.tick(2.0)                                    # a two-second gap: stale, so hold
    assert held.reason == "stale_feed"
    assert float(loop.bridge.safety.state.yaw_rate) == 0.0
    assert float(loop.bridge.safety.state.pitch_rate) == 0.0
