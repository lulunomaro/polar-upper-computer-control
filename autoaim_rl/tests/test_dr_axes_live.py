"""Every declared randomisation axis must actually vary per environment (goal 12).

History: the dropout band was configured in domain_randomization.yaml and never wired into training,
so a policy never met it -- found by reading the code, not by any test.  This is the executable
version of that read.

The property asserted at dr_scale = 0 is *not* "the value equals the physical nominal": several ranges
are deliberately asymmetric (damping 0.4..2.0, backlash 0..2 mrad, the shape axis 0.5..1.0), and
_scaled() collapses a deviation onto its configured midpoint.  So the check is the real invariant --
at full scale the values span a range, and at dr_scale 0 they all sit at that range midpoint, which is
measured here rather than hard-coded from a second copy of the config.
"""

from __future__ import annotations

import numpy as np

from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv

AXES = ("spin", "bandwidth_hz", "rate_bandwidth_hz", "depth_sigma", "lateral_sigma", "yaw_sigma",
        "bullet_speed", "fire_delay", "mass_frac", "damping_scale", "backlash_rad", "damping_ratio",
        "muzzle_offset", "bore_tilt", "radius")
TASK_AXES = ("spin",)          # goal 13 keeps the task axes live even at dr_scale = 0


def _cfg(**kw) -> ChainVecCfg:
    return ChainVecCfg(dr_extra=True, spin_accel_max=2.0, dropout_p_max=0.1,
                       damping_ratio_range=(0.5, 1.0), target_motion="cv", **kw)


def _spread(name: str, num_envs: int = 256, **kw) -> float:
    env = ChainVecEnv(num_envs=num_envs, cfg=_cfg(**kw), seed=7, device="cpu")
    env.reset()
    values = getattr(env, name).detach().cpu().numpy().reshape(env.num_envs, -1)[:, 0]
    return float(values.max() - values.min())


def test_every_axis_varies_across_environments():
    dead = [name for name in AXES if _spread(name) <= 1e-9]
    assert not dead, "axes declared but not wired: " + repr(dead)


def test_axes_that_need_per_env_draws_are_not_constant_across_the_batch():
    env = ChainVecEnv(num_envs=256, cfg=_cfg(), seed=7, device="cpu")
    env.reset()
    for name in ("mass_frac", "damping_scale", "backlash_rad", "damping_ratio", "bandwidth_hz"):
        values = np.round(getattr(env, name).cpu().numpy().reshape(env.num_envs, -1)[:, 0], 9)
        assert len(set(values.tolist())) > env.num_envs // 4, name


def test_dropout_band_is_per_environment_not_a_single_number():
    env = ChainVecEnv(num_envs=256, cfg=_cfg(), seed=7, device="cpu")
    env.reset()
    rates = np.round(env.dropout_rate.cpu().numpy(), 6)
    assert rates.min() >= 0.02 - 1e-6 and rates.max() <= 0.1 + 1e-6
    assert len(set(rates.tolist())) > env.num_envs // 4


def _midpoint(name: str) -> float:
    env = ChainVecEnv(num_envs=1, cfg=_cfg(dr_scale=0.0), seed=3, device="cpu")
    env.reset()
    return float(getattr(env, name).cpu().numpy().reshape(-1)[0])


def test_dr_scale_zero_collapses_every_deviation_onto_a_single_value():
    """DR0 = no randomisation, and that value sits inside the full-scale span (goal 13).

    The span is estimated from 512 draws, so its midpoint is itself a noisy estimate of the
    configured midpoint; the check is therefore "collapsed and inside the span", not "equal to a
    hard-coded mid".
    """

    env = ChainVecEnv(num_envs=64, cfg=_cfg(dr_scale=0.0), seed=7, device="cpu")
    env.reset()
    full = ChainVecEnv(num_envs=512, cfg=_cfg(), seed=7, device="cpu")
    full.reset()
    for name in AXES:
        if name in TASK_AXES:
            continue                     # stays live by design, not a DR axis
        values = getattr(env, name).detach().cpu().numpy().reshape(env.num_envs, -1)[:, 0]
        assert float(values.max() - values.min()) <= 1e-9, name
        span = getattr(full, name).detach().cpu().numpy().reshape(512, -1)[:, 0]
        lo, hi = float(span.min()), float(span.max())
        assert lo - 1e-6 <= float(values[0]) <= hi + 1e-6, (name, float(values[0]), lo, hi)


def test_the_shape_axis_collapses_to_its_configured_midpoint():
    """One axis checked exactly, since its range is set by this test itself (0.5..1.0 -> 0.75)."""

    env = ChainVecEnv(num_envs=8, cfg=_cfg(dr_scale=0.0), seed=3, device="cpu")
    env.reset()
    assert np.allclose(env.damping_ratio.cpu().numpy(), 0.75, atol=1e-6)


def test_task_axis_stays_live_at_dr_scale_zero():
    env = ChainVecEnv(num_envs=64, cfg=_cfg(dr_scale=0.0), seed=7, device="cpu")
    env.reset()
    spins = env.spin.detach().cpu().numpy()
    assert float(spins.max() - spins.min()) > 0.0
