"""The safety limits must come from configs/deployment.yaml, not from a second copy in code.

History: the yaml has carried ``target_invalid_timeout_s`` (and the joint/rate limits) all along while
the wrapper used its own dataclass defaults, so editing the yaml changed nothing -- and the two had
already drifted (yaml 0.3 s against the wrapper default of 0.12 s).
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.config import load_config          # noqa: E402
from deployment.safety import FirePermission, SafetyLimits, load_limits  # noqa: E402


def test_limits_come_from_the_config():
    cfg = load_config("deployment")
    limits = load_limits(cfg)
    safety = cfg["safety"]
    assert limits.max_hit_correction_m == float(safety["max_hit_point_correction_m"])
    assert limits.fire.max_aim_error_deg == float(safety["fire_permission"]["max_aim_error_deg"])
    assert limits.fire.cooldown_s == float(safety["fire_permission"]["cooldown_s"])
    assert limits.fire.max_measurement_age_s == float(safety["target_invalid_timeout_s"])
    assert list(limits.pitch_limits_rad) == [float(v) for v in safety["joint_limits_rad"]["pitch"]]


def test_defaults_and_config_agree_on_the_staleness_limit():
    """The dataclass default is what a caller with no config gets; it must not contradict the yaml."""

    cfg = load_config("deployment")
    assert FirePermission().max_measurement_age_s == float(cfg["safety"]["target_invalid_timeout_s"])


def test_a_missing_config_keeps_the_defaults():
    limits = load_limits({})
    assert limits == SafetyLimits()


def test_partial_config_only_overrides_what_it_names():
    limits = load_limits({"safety": {"target_invalid_timeout_s": 0.45}})
    assert limits.fire.max_measurement_age_s == 0.45
    assert limits.max_hit_correction_m == SafetyLimits().max_hit_correction_m

