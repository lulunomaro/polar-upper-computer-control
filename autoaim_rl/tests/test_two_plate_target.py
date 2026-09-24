"""The two-plate target must mean the same thing in both engines (goal 9 / 22).

The twin parks the pair it does not carry far below the floor so those plates are neither visible nor
hittable; the independent engine now uses the same convention, which is what makes a 2-vs-4-plate row
comparable across engines.  Measured effect of the change (fixed radius 0.3205, 2 seeds): MuJoCo 0.730
-> 0.865 at 0 rad/s and 0.539 -> 0.247 at 10 rad/s; twin 9.27 -> 4.28 hits/episode and 5.25 -> 1.77.
"""

from __future__ import annotations

import math

import numpy as np

from gimbal_lab.assets.gimbal_asset import ChainTargetRing


def test_four_plates_sit_on_the_ring():
    ring = ChainTargetRing(distance_m=5.0, spin_rad_s=0.0, ring_radius_m=0.3205)
    plates, normals = ring.state(0.0)
    centre = np.array([5.0, 0.0, ring.height])
    assert np.allclose(np.linalg.norm(plates - centre, axis=-1), 0.3205, atol=1e-12)


def test_two_plate_parks_the_opposite_pair_and_keeps_a_crossing_pair():
    ring = ChainTargetRing(distance_m=5.0, spin_rad_s=0.0, ring_radius_m=0.3205, two_plate=True)
    plates, normals = ring.state(0.0)
    centre = np.array([5.0, 0.0, ring.height])
    # plates 1 and 3 are gone (parked at the twin convention), 0 and 2 remain on the circle
    assert np.allclose(plates[1], -100.0) and np.allclose(plates[3], -100.0)
    assert np.allclose(np.linalg.norm(plates[0] - centre), 0.3205, atol=1e-12)
    assert np.allclose(np.linalg.norm(plates[2] - centre), 0.3205, atol=1e-12)
    # the surviving pair is diametrically opposite, i.e. a 180 deg crossing target
    delta = plates[2] - plates[0]
    assert abs(np.linalg.norm(delta) - 2 * 0.3205) < 1e-9


def test_normals_stay_unit_for_the_surviving_pair():
    ring = ChainTargetRing(spin_rad_s=7.0, ring_radius_m=0.3205, two_plate=True)
    for t in (0.0, 0.13, 0.4):
        _, normals = ring.state(t)
        assert np.allclose(np.linalg.norm(normals, axis=-1), 1.0, atol=1e-12)

