"""Every metric section 18 lists must be reported, and none may be degenerate (goal 18).

The audit found two missing entries -- per-axis tracking error and miss rate -- while the rest of the
list was present.  The per-axis split matters beyond completeness: a single bore-to-reference magnitude
cannot say which axis is lagging, and on the robot the axes have different budgets (the plant-shape
collapse was a 1.7 deg ELEVATION bias with azimuth untouched, invisible in the aggregate number).
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from eval_checkpoint import load_policy                 # noqa: E402
from final_comparison import rl_action_fn               # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg, ChainVecEnv  # noqa: E402

# the list in the spec, mapped onto the reported keys
REQUIRED = {
    "episode_reward": "mean_episode_reward",
    "hit_rate": "hit_rate",
    "miss_rate": "miss_rate",
    "center_hit_rate": "center_hit_rate",
    "shots_fired": "shots",
    "shots_per_hit": "shots_per_hit",
    "time_to_first_hit": "time_to_first_hit_s",
    "time_to_kill_or_damage": "damage_per_second",
    "aim_error": "aim_error_deg",
    "yaw_tracking_error": "yaw_tracking_error_deg",
    "pitch_tracking_error": "pitch_tracking_error_deg",
    "motor_saturation_rate": "saturation_rate",
    "joint_limit_events": "joint_limit_events",
    "fire_while_target_invalid": "fire_while_invalid",
    "pnp_dropout_recovery": "dropout_recovery_s",
}


def _info() -> dict:
    policy = load_policy(ROOT / "checkpoints" / "best_actor.pt")
    fn = rl_action_fn(policy, memory=True)
    env = ChainVecEnv(num_envs=64,
                      cfg=ChainVecCfg(spin_rad_s=(0.0, 10.0), base_lead="ring_track"),
                      seed=1, device="cpu")
    env.reset()
    info = {}
    for _ in range(200):
        _, _, _, _, _, info = env.step(fn(env))
    return info


def test_every_spec_metric_is_reported():
    info = _info()
    missing = [name for name, key in REQUIRED.items() if key not in info]
    assert not missing, "spec metrics not reported: " + repr(missing)


def test_no_metric_is_degenerate():
    info = _info()
    bad = []
    for key in REQUIRED.values():
        value = info.get(key)
        if value is None or not math.isfinite(float(value)):
            if key == "time_to_first_hit_s":       # legitimately nan when nothing hit
                continue
            bad.append((key, value))
    assert not bad, "non-finite metrics: " + repr(bad)


def test_per_axis_tracking_error_is_not_just_the_magnitude():
    """The two axes must be reported independently or a one-axis bias stays invisible."""

    info = _info()
    yaw = float(info["yaw_tracking_error_deg"])
    pitch = float(info["pitch_tracking_error_deg"])
    total = float(info["tracking_error_deg"])
    assert yaw > 0.0 and pitch > 0.0
    # the aggregate is the angle from bore to reference, so it can never be smaller than either axis
    assert total >= max(yaw, pitch) - 1e-6, (total, yaw, pitch)


def test_rates_are_consistent_with_their_counts():
    info = _info()
    shots = float(info["shots"])
    hits = float(info["hits"])
    if shots > 1.0:
        assert abs(float(info["hit_rate"]) - hits / shots) < 0.05
        assert 0.0 <= float(info["miss_rate"]) <= 1.0

