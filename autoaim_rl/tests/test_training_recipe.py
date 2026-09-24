"""A training run must record the recipe that produced it (goal sections 15/36).

Two gaps found while preparing the single-axis shape experiment:

* scripts/train_recurrent_ppo.py had no way to set damping_ratio_range at all, so A2 could not have been
  run -- the shape axis was reachable only from the evaluation CLI;
* the training JSON recorded no configuration, so a finished run could not prove which recipe produced it.
  That is the defect that already produced one wrong verdict in this repo (a report quoting another arm)
  and it would make a single-axis experiment unattributable by construction.

Both are fixed; these tests keep them fixed without paying for a training run.
"""

from __future__ import annotations

import argparse
import inspect
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from common.config import load_config                                    # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv       # noqa: E402
from train_recurrent_ppo import _damping_range, build_recipe             # noqa: E402

REQUIRED = ("base_lead", "damping_ratio_range", "dropout_p", "dropout_p_max", "target_motion",
            "spin_rad_s", "dr_extra", "dr_scale", "motion_curriculum", "rollout_length")


def _args(**over):
    base = dict(base_lead="ring_track", near_frac=0.0, far_frac=0.25, motion_curriculum=False,
                stage_threshold_scale=0.65, stage_cap=60)
    base.update(over)
    return argparse.Namespace(**base)


def test_the_damping_flag_maps_one_value_to_a_pinned_zeta():
    assert _damping_range(None) == (1.0, 1.0)
    assert _damping_range([0.6]) == (0.6, 0.6)
    assert _damping_range([0.5, 1.0]) == (0.5, 1.0)


def test_the_training_cli_exposes_the_shape_axis():
    """Without this flag the shape experiment cannot be launched at all."""

    import train_recurrent_ppo as trainer

    source = inspect.getsource(trainer.main)
    assert "--damping_ratio" in source


def test_the_recipe_records_the_run_defining_fields():
    env = ChainVecEnv(num_envs=8,
                      cfg=ChainVecCfg(damping_ratio_range=(0.5, 1.0), far_frac=0.25,
                                      base_lead="ring_track"),
                      seed=1, device="cpu")
    recipe = build_recipe(env, _args(), load_config("rl"))
    for key in REQUIRED:
        assert key in recipe, key
    assert recipe["damping_ratio_range"] == [0.5, 1.0]
    assert recipe["far_frac"] == 0.25
    assert recipe["rollout_length"] == 24


def test_the_recipe_separates_the_two_arms_an_experiment_would_compare():
    """The whole point: two runs differing only in the shape axis must be distinguishable from the JSON."""

    default_env = ChainVecEnv(num_envs=4, cfg=ChainVecCfg(), seed=1, device="cpu")
    shaped_env = ChainVecEnv(num_envs=4, cfg=ChainVecCfg(damping_ratio_range=(0.5, 1.0)),
                             seed=1, device="cpu")
    rl = load_config("rl")
    a = build_recipe(default_env, _args(), rl)
    b = build_recipe(shaped_env, _args(), rl)
    differing = [k for k in a if a[k] != b[k]]
    assert differing == ["damping_ratio_range"], differing