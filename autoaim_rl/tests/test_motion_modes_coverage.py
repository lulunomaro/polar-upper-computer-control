"""Eval tooling must be able to select every translation mode goal 9 defines.

Found by audit: the delivered checkpoint had only ever been scored on the static mode, and
--target_motion did not even accept s_curve or stop_and_go, so two of the six modes in the spec were
not reachable from the command line.  Scoring them (evaluation/reports/MOTION_COVERAGE_20260924.md)
showed the delivered model loses 4-9x going from static to ANY translation.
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

from gimbal_lab.envs.chain_vec_env import ChainVecCfg

SPEC_MODES = ("static", "cv", "constant_accel", "s_curve", "stop_and_go", "random_accel")


def test_every_spec_motion_mode_is_a_valid_config():
    for mode in SPEC_MODES:
        cfg = ChainVecCfg(target_motion=mode)
        assert cfg.target_motion == mode


def test_every_spec_motion_mode_is_reachable_from_the_eval_cli():
    from eval_checkpoint import main

    src = inspect.getsource(main)
    for mode in SPEC_MODES:
        assert '"' + mode + '"' in src, "eval_checkpoint cannot select " + mode


def test_an_unknown_mode_is_still_rejected():
    try:
        ChainVecCfg(target_motion="teleport")
    except Exception:
        return
    # the env may accept it at config time and fail at reset; either way it must not run
    from gimbal_lab.envs.chain_vec_env import ChainVecEnv

    env = ChainVecEnv(num_envs=2, cfg=ChainVecCfg(target_motion="teleport"), seed=0, device="cpu")
    try:
        env.reset()
    except ValueError:
        return
    raise AssertionError("an unknown target_motion must not be accepted")

