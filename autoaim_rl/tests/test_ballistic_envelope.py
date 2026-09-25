"""Goal §24's ballistic envelope has to hold on the *training* side too.

`ballistic/solver.py` refuses geometries it cannot solve (``min_range_m = 0.30``, ``max_range_m = 20``,
``max_pitch_rad = 1.20``) and the deployment bridge now holds the last valid reference instead of publishing
the refused one.  The twin's closed form only checks reachability, so it *did* aim -- and fire -- inside
0.30 m: measured on the delivered arm, 1.688 % of the training mix, 5.371 % of the point-blank (0.45 m)
bucket and 7.891 % of the near bucket sit in a regime the robot has no solution for.  `ballistic_envelope`
mirrors the solver's limits (hold the current gimbal, block the trigger), so a retrain learns the world the
robot has.  Off by default: the delivered arm trained without it.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv      # noqa: E402


def _run(distance: float, guard: bool, ticks: int = 60, num_envs: int = 8, fire: float = 1.0):
    cfg = ChainVecCfg(episode_seconds=ticks / 100.0, base_lead="ring_track", spin_rad_s=(0.0, 0.0),
                      distance_m=(distance, distance), near_frac=0.0, far_frac=0.0,
                      ballistic_envelope=guard)
    env = ChainVecEnv(num_envs=num_envs, cfg=cfg, seed=1, device="cpu")
    env.reset()
    action = np.zeros((num_envs, 4), np.float32)
    action[:, 3] = fire                       # always ask to fire, so the block is what stops it
    info = {}
    for _ in range(ticks):
        _, _, _, _, _, info = env.step(action)
    return env, info


def test_the_axis_is_off_by_default():
    assert ChainVecCfg().ballistic_envelope is False
    _, info = _run(4.703, guard=False)
    assert info["out_of_envelope_steps"] == 0.0


def test_inside_the_envelope_nothing_is_blocked():
    _, info = _run(4.703, guard=True)
    assert info["out_of_envelope_steps"] == 0.0
    assert info["shots"] > 0.0


def test_outside_the_envelope_the_trigger_is_blocked():
    """0.45 m to the ring centre: the near plate is ~0.20 m from the muzzle on ~half the ticks.

    Measured with an always-fire command (60 ticks, 8 envs): 2.12 shots/episode without the guard, 0.00 with
    it -- every firing opportunity in that run lands on a geometry the robot's solver refuses.  (The blocked
    share is not a step function in distance: at 0.20 m centre the *far* plate sits at ~0.40 m, which the
    solver accepts.)
    """

    off = _run(0.45, guard=False)[1]
    env, info = _run(0.45, guard=True)
    assert off["shots"] > 1.0, off["shots"]
    assert info["shots"] == 0.0, info["shots"]
    assert info["out_of_envelope_steps"] > 0.3, info["out_of_envelope_steps"]
