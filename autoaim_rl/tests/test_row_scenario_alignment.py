"""A cross-engine row must describe ONE scenario in both columns (goal 18/22).

Found by audit: the section 22 table printed the twin Translation row (speed sampled 0.5-5 m/s, heading
band +-50 deg) next to a MuJoCo row at a fixed 1.5 m/s purely lateral -- two different scenarios in one
line.  Aligning them did NOT close the gap (twin 0.073 against MuJoCo 0.223), so the twin weakness is
real, but the number has to mean one scenario either way.
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from gimbal_lab.envs.chain_vec_env import ChainVecCfg        # noqa: E402


def test_heading_band_defaults_to_the_historical_value():
    assert ChainVecCfg().target_heading_band_deg == 50.0


def test_band_zero_is_purely_lateral():
    """At band 0 the sampled velocity must be exactly +-y, i.e. what the MuJoCo rows use."""

    import numpy as np

    from gimbal_lab.envs.chain_vec_env import ChainVecEnv

    env = ChainVecEnv(num_envs=64,
                      cfg=ChainVecCfg(target_motion="cv", target_speed_mps=(1.5, 1.5),
                                      target_heading_band_deg=0.0),
                      seed=3, device="cpu")
    env.reset()
    vel = env.target_vel.cpu().numpy()
    assert np.allclose(vel[:, 0], 0.0, atol=1e-6)          # no depth component at all
    assert np.allclose(np.abs(vel[:, 1]), 1.5, atol=1e-6)  # speed pinned, sign free
    assert np.allclose(vel[:, 2], 0.0, atol=1e-9)


def test_the_two_translation_rows_pin_both_speed_and_band():
    """The table rows must not fall back to the sampled distribution."""

    src = (ROOT / "scripts" / "sim2sim_acceptance_table.py").read_text(encoding="utf8")
    for label in ("Translation", "Spin + move"):
        # the row tuple, not the docstring that also mentions these names
        marker = '(' + chr(34) + label + chr(34) + ', {'
        start = src.index(marker)
        row = src[start:start + 420]
        assert "target_speed_mps" in row, label + " must pin the speed"
        assert "target_heading_band_deg" in row, label + " must pin the heading band"

