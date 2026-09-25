"""Goal §24's regime rule has to reach the robot, not just exist as a constructor argument.

`StaticGateBridgeTest` proves the *mechanism* (`deployment/pnp_bridge.py` drops the learned correction while
the robust estimated spin is below `static_gate_omega`).  Until 2026-09-26 nothing set it: the node built the
bridge with `onnx_path` alone, `configs/deployment.yaml` had no key for it and `sim2real/autoaim_tuning.py`
had no field.  This test pins the wiring, and the config carries the measurement that justifies it:

  independent engine (harness + robust LSQ estimator, 4 seeds x 4 distances x 6 s), delivered arm:
  spin 0   0.868 -> 0.903   (the analytic base is 0.901, i.e. the static correction is pure noise)
  spin 5   0.360 -> 0.365 | spin 10  0.351 -> 0.386 | spin 20  0.412 -> 0.446

Note that the §22 acceptance table is still scored with the rule *off on both columns* (the twin has no
matching switch), so its rows describe the bare policy while the robot runs policy + rule; giving the twin
the same rule is on the retrain list.
"""

from __future__ import annotations

from pathlib import Path
import sys

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from sim2real.autoaim_tuning import FieldTuning, LIMITS                      # noqa: E402

NODE = ROOT / "nuc_bringup" / "rl_autoaim_node_twin.py"
CONFIG = ROOT / "configs" / "deployment.yaml"


def _config_value() -> float:
    return float(yaml.safe_load(CONFIG.read_text(encoding="utf8"))["regime"]["static_gate_omega_rad_s"])


def test_the_config_carries_the_gate_and_a_usable_value():
    value = _config_value()
    assert value > 0.0, "0 disables the rule; the delivered config should ship it enabled"
    assert value <= LIMITS["static_gate_omega_rad_s"][1]


def test_the_field_tuning_default_agrees_with_the_config():
    """Two places hold this number; they must not drift apart."""

    assert FieldTuning().static_gate_omega_rad_s == pytest.approx(_config_value())


def test_the_node_passes_it_to_the_bridge():
    src = NODE.read_text(encoding="utf8")
    assert 'cfg.get("regime"' in src, "the node has to read the config's regime block"
    assert "static_gate_omega=" in src, "and hand it to the bridge"
