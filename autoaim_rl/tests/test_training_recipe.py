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
from train_recurrent_ppo import _damping_range, build_recipe, effective_learning_rate  # noqa: E402

REQUIRED = ("base_lead", "damping_ratio_range", "dropout_p", "dropout_p_max", "target_motion",
            "spin_rad_s", "dr_extra", "dr_scale", "motion_curriculum", "rollout_length",
            # the optimisation half of the recipe: C1b is "8x the batch and scale the step with it",
            # and a run whose LR/num_envs cannot be read back cannot be attributed to a batch size
            "num_envs", "iterations", "seed", "learning_rate", "epochs")


def _args(**over):
    base = dict(base_lead="ring_track", near_frac=0.0, far_frac=0.25, motion_curriculum=False,
                stage_threshold_scale=0.65, stage_cap=60,
                # the recipe records these now, so a Namespace built by hand has to carry them: that
                # is the point of the contract -- a run cannot be attributed without its batch size
                num_envs=256, iterations=200, seed=7, learning_rate=None)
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


def test_the_learning_rate_can_be_overridden_and_the_effective_value_is_recorded():
    """C1b has to scale the step with the batch without editing the shared yaml."""

    import train_recurrent_ppo as trainer

    source = inspect.getsource(trainer.main)
    assert "--learning_rate" in source
    rl = load_config("rl")
    yaml_lr = float(rl["learning_rate"])
    assert effective_learning_rate(_args(learning_rate=None), rl) == yaml_lr
    assert effective_learning_rate(_args(learning_rate=8e-4), rl) == 8e-4
    env = ChainVecEnv(num_envs=8, cfg=ChainVecCfg(base_lead="ring_track"), seed=1, device="cpu")
    recipe = build_recipe(env, _args(num_envs=8, iterations=3, seed=5, learning_rate=8e-4), rl)
    assert recipe["learning_rate"] == 8e-4
    assert recipe["num_envs"] == 8 and recipe["iterations"] == 3 and recipe["seed"] == 5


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
