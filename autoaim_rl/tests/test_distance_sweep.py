"""The harness must be able to score the distance axis (goal 9 / 22).

Motivation: every twin-vs-MuJoCo comparison so far ran at 5 m, while the delivered model was trained
with an 8-12 m bucket.  Scoring one distance hid the one row where the engines disagree most -- the
8 m static row (twin 0.378 against MuJoCo 0.617) -- so the axis is now reachable from the CLI and
pinned here.
"""

from __future__ import annotations

import inspect

from simsim_mujoco.sim2sim_eval import main, run_scenario


def test_run_scenario_takes_a_distance():
    params = inspect.signature(run_scenario).parameters
    assert "distance_m" in params
    assert float(params["distance_m"].default) == 5.0


def test_cli_accepts_several_distances():
    src = inspect.getsource(main)
    assert "--distances" in src
    assert "distances_m" in src


def test_each_distance_gets_its_own_row():
    src = inspect.getsource(main)
    assert "for distance in distances" in src
    # a multi-distance run must not pool the rows together: the key carries the distance
    assert "_d{distance:g}m" in src
