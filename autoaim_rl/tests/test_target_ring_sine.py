from __future__ import annotations

import numpy as np

from gimbal_lab.assets.gimbal_asset import ChainTargetRing


def test_zero_sine_matches_constant_spin():
    ring = ChainTargetRing(spin_rad_s=6.0)
    plain = ChainTargetRing(spin_rad_s=6.0, spin_sine_amp_rad_s=0.0, spin_sine_hz=0.0)
    for t in (0.0, 0.125, 1.0, 3.7):
        assert abs(ring.phase(t) - plain.phase(t)) < 1e-12
        assert abs(ring.rate(t) - plain.rate(t)) < 1e-12


def test_phase_is_the_running_integral_of_the_rate():
    base, amp, hz = 10.0, 10.0, 1.0
    ring = ChainTargetRing(spin_rad_s=base, spin_sine_amp_rad_s=amp, spin_sine_hz=hz)
    period = 1.0 / hz
    assert abs(ring.phase(period) - base * period) < 1e-12
    dt = 1e-6
    for t in (0.0, 0.05, 0.25, 0.5, 0.75, 0.95):
        numeric = (ring.phase(t + dt) - ring.phase(t - dt)) / (2.0 * dt)
        assert abs(numeric - ring.rate(t)) < 1e-6


def test_rate_really_crosses_zero_when_amplitude_exceeds_base():
    """amp > base is the hardest row: the ring genuinely reverses twice per period.

    Note the sign convention: the rate is ``base + amp*sin``, so the *low* end is ``base - amp``.  
    A row like ``15 +/- 15`` therefore swings 0..30 and only touches zero, while ``amp > base`` is 
    what produces negative rates -- and the twin's own row list is written accordingly.
    """
    base, amp, hz = 15.0, 20.0, 1.0
    ring = ChainTargetRing(spin_rad_s=base, spin_sine_amp_rad_s=amp, spin_sine_hz=hz)
    rates = [ring.rate(t) for t in np.linspace(0.0, 1.0 / hz, 101)]
    assert min(rates) < -4.0 and max(rates) > 30.0
    signs = [1 if r > 0 else -1 for r in rates if abs(r) > 1e-9]
    flips = sum(1 for a, b in zip(signs, signs[1:]) if a != b)
    assert flips == 2


def test_amplitude_equal_to_base_only_touches_zero():
    """The boundary case: ``15 +/- 15`` reaches 0 exactly twice per period without reversing."""
    ring = ChainTargetRing(spin_rad_s=15.0, spin_sine_amp_rad_s=15.0, spin_sine_hz=1.0)
    rates = [ring.rate(t) for t in np.linspace(0.0, 1.0, 201)]
    assert min(rates) > -1e-9 and max(rates) > 29.9


def test_plates_stay_on_the_ring_circle():
    ring = ChainTargetRing(spin_rad_s=0.0, spin_sine_amp_rad_s=20.0, spin_sine_hz=2.0)
    centre = np.array([ring.distance, 0.0, ring.height])
    for t in (0.0, 0.2, 0.37):
        plates, normals = ring.state(t)
        assert plates.shape == (4, 3) and normals.shape == (4, 3)
        assert np.allclose(np.linalg.norm(plates - centre, axis=-1), ring.radius, atol=1e-12)
        assert np.allclose(np.linalg.norm(normals, axis=-1), 1.0, atol=1e-12)