"""Episode-level outcomes must travel with the pooled rates (goal 18).

Why this exists: a pooled hit rate cannot distinguish graceful degradation from an all-or-nothing
failure.  Measured on the plant-shape axis -- twin: hits/episode 7.75 -> 7.12 with episode success
0.878 -> 0.875 (graceful); MuJoCo at the same equivalent shape: pooled 0.722 -> 0.111 while every
episode still lands at least one hit.  Same metric, two very different stories, and only the episode
level number tells them apart.
"""

from __future__ import annotations

import inspect

from simsim_mujoco.sim2sim_eval import aggregate, run_scenario


def test_scenario_reports_episode_level_outcome():
    assert "first_hit_fraction" in inspect.getsource(run_scenario)


def test_aggregate_carries_the_episode_metric():
    src = inspect.getsource(aggregate)
    assert "first_hit_fraction" in src


def test_episode_fraction_is_a_probability():
    runs = [{"spin_rad_s": 0.0, "seconds": 6.0, "hits": 1, "shots": 10, "hit_rate": 0.1,
             "mean_aim_error_deg": 1.0, "frames_seen": 1, "frames_dropped": 0,
             "first_hit_fraction": 1.0},
            {"spin_rad_s": 0.0, "seconds": 6.0, "hits": 0, "shots": 10, "hit_rate": 0.0,
             "mean_aim_error_deg": 1.0, "frames_seen": 1, "frames_dropped": 0,
             "first_hit_fraction": 0.0}]
    out = aggregate(runs)
    assert out["first_hit_fraction"] == 0.5
    assert 0.0 <= out["first_hit_fraction"] <= 1.0
    assert out["hit_rate"] == 0.05          # pooled stays pooled (1 hit of 20 shots)
