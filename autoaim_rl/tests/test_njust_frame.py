"""The robot-side adaptor: the tracker's geometry in, the observation the actor was trained on out.

The NUC trial failed because the RL chain carried its own detector; the agreed replacement is that the
container publishes the ring geometry and the RL side only adapts it.  That adaptor is the last mile, so
these tests pin the two things that silently change the task if they drift: which plate counts as
measured, and the plate's yaw.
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

from common.measurement_model import FACING_COS_THRESHOLD, MAX_PLATE_RANGE_M   # noqa: E402
from deployment.njust_frame import (AIM_POINTS, FRAME_DIM, N_STATE, NjustFrame,  # noqa: E402
                                    armor_yaw, closest_plate, parse_frame, selected_sample)
from deployment.pnp_bridge import PnpActorBridge                              # noqa: E402

RING_R = 0.3205


def _frame(points, centre=(0.0, 0.0, 0.0), control=True, shoot=False, capture_t=1.5):
    """Note the two ``centre`` arguments at every call site: the frame's EKF state and the ring the
    points were generated from must be the same, otherwise the derived normals point the wrong way."""

    state = np.zeros(N_STATE)
    state[:3] = centre
    return NjustFrame(state=state, points=np.asarray(points, dtype=float),
                      control=control, shoot=shoot, capture_t=capture_t)


def _ring(centre=(0.0, 0.0, 0.0), distance=5.0, phase=0.0):
    """Four plates on the ring, the ring centre ``distance`` ahead of the muzzle."""

    out = []
    for k in range(AIM_POINTS):
        angle = phase + k * math.pi / 2.0
        out.append([centre[0] + RING_R * math.cos(angle),
                    centre[1] + RING_R * math.sin(angle),
                    centre[2]])
    return out


def test_the_layout_matches_the_documented_contract():
    assert (N_STATE, AIM_POINTS, FRAME_DIM) == (11, 4, 26)
    doc = (ROOT / "docs" / "AUTOAIM_NJUST_INTERFACE.md").read_text(encoding="utf8")
    assert "合计 26 = 11 + 12 + 1 + 1 + 1" in doc


def test_a_frame_is_validated_before_it_is_used():
    good = np.zeros(FRAME_DIM)
    good[N_STATE + 12] = 1.0
    frame = parse_frame(good)
    assert frame.control is True and frame.shoot is False
    assert frame.points.shape == (AIM_POINTS, 3)
    with pytest.raises(ValueError):
        parse_frame(good[:-1])
    bad = good.copy()
    bad[3] = float("nan")
    with pytest.raises(ValueError):
        parse_frame(bad)


def test_the_measured_plate_is_the_most_face_on_one():
    """Same rule as the camera model, so the actor gets the plate it was trained to see."""

    # ring centre 5 m ahead; the plate at phase 0 points straight back at the muzzle
    frame = _frame(_ring(centre=(5.0, 0.0, 0.0)), centre=(5.0, 0.0, 0.0))
    index = closest_plate(frame)
    normal = frame.points[index] - frame.centre
    normal = normal / np.linalg.norm(normal)
    to_muzzle = -np.asarray(frame.points[index]) / np.linalg.norm(frame.points[index])
    assert float(normal @ to_muzzle) > FACING_COS_THRESHOLD
    assert index == 2                      # the plate at phase pi faces the muzzle


def test_a_plate_beyond_the_trained_range_is_refused():
    frame = _frame(_ring(centre=(MAX_PLATE_RANGE_M + 3.0, 0.0, 0.0)),
                   centre=(MAX_PLATE_RANGE_M + 3.0, 0.0, 0.0))
    assert closest_plate(frame) is None
    assert selected_sample(frame) is None


def test_an_unlocked_tracker_yields_no_sample():
    frame = _frame(_ring(centre=(5.0, 0.0, 0.0)), centre=(5.0, 0.0, 0.0), control=False)
    assert closest_plate(frame) is not None      # the geometry is still usable
    assert selected_sample(frame) is None        # but nothing is measured until the tracker locks


def test_the_sample_carries_the_yaw_the_twin_builds():
    frame = _frame(_ring(centre=(5.0, 0.0, 0.0)), centre=(5.0, 0.0, 0.0), capture_t=2.25)
    sample = selected_sample(frame)
    assert sample is not None
    point = np.asarray(sample.position)
    expected = math.atan2(point[1] - frame.centre[1], point[0] - frame.centre[0])
    assert sample.armor_yaw == pytest.approx(expected, abs=1e-12)
    assert sample.capture_t == pytest.approx(2.25)


def test_the_sample_drives_the_bridge_into_a_finite_twenty_one_dim_observation():
    """End to end across the seam: geometry -> sample -> bridge -> the trained contract."""

    frame = _frame(_ring(centre=(5.0, 0.0, 0.0)), centre=(5.0, 0.0, 0.0), control=True, shoot=True)
    sample = selected_sample(frame)
    bridge = PnpActorBridge(policy_fn=lambda obs, hidden: (np.zeros(3), 1.0, hidden),
                            base_lead="ring_track")
    command = None
    for tick in range(40):                      # a few frames so the tracker has history
        fresh = sample if tick % 5 == 0 else None
        command = bridge.step(tick * 0.01, fresh, yaw=0.0, pitch=0.0)
    assert command is not None
    assert command.obs.shape == (21,)
    assert np.isfinite(command.obs).all()
    # the yaw the adaptor derived is the yaw the observation carries
    assert command.obs[3] == pytest.approx(math.sin(sample.armor_yaw), abs=1e-6)
    assert command.obs[4] == pytest.approx(math.cos(sample.armor_yaw), abs=1e-6)
