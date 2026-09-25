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

import numpy as np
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

def test_the_config_names_the_id_channel_and_a_dwell():
    """The plain estimator folds above ~5 rad/s, i.e. it closes the gate while the target *is* rotating.
    The shipped config therefore selects the id channel and requires a dwell (measured paired over 6 seeds x
    4 distances: the id channel is exactly neutral on the spin rows, the plain one is not)."""

    regime = yaml.safe_load(CONFIG.read_text(encoding="utf8"))["regime"]
    assert regime["gate_estimator"] == "id"
    assert float(regime["gate_dwell_s"]) > 0.0
    assert float(regime["static_gate_omega_rad_s"]) > 0.0


def test_the_node_forwards_the_gate_estimator_and_the_dwell():
    src = NODE.read_text(encoding="utf8")
    assert "gate_estimator=" in src and "gate_dwell_s=" in src


def _corrections(bridge, samples, dt=1.0 / 30.0):
    """Drive the bridge with a plate stream; return (largest, final) correction magnitude."""

    yaw, pitch = 0.0, 0.0
    biggest, final = 0.0, 0.0
    for k, sample in enumerate(samples):
        cmd = bridge.step(k * dt, sample, yaw, pitch)
        yaw, pitch = cmd.yaw_ref, cmd.pitch_ref
        biggest = max(biggest, float(abs(cmd.delta).max()))
        final = float(abs(cmd.delta).max())
    return biggest, final


def test_the_id_channel_keeps_the_correction_while_the_ring_turns():
    """The rule says "drop the correction while the target is *not* rotating"; folding the rate makes the
    plain estimator close the gate on a 20 rad/s ring, which is the opposite."""

    import math as _math

    from deployment.pnp_bridge import PlateSample, PnpActorBridge

    def pushy(obs, hidden):
        return np.array([0.4, 0.0, 0.0]), 1.0, hidden

    def spin_stream(rate, frames=40, dt=1.0 / 30.0):
        spacing = _math.pi / 2.0
        theta = 0.0
        out = []
        for k in range(frames):
            theta += rate * dt
            index = int(theta // spacing) % 4
            pos = np.array([5.0 + 0.3205 * _math.cos(theta), 0.3205 * _math.sin(theta), 0.35])
            out.append(PlateSample(pos, theta + index * spacing, 0.7, k * dt, int(index)))
        return out

    kwargs = {"static_gate_omega": 0.5, "gate_estimator": "id", "gate_dwell_s": 0.2}
    _, spinning_final = _corrections(PnpActorBridge(policy_fn=pushy, base_lead="ring_track", **kwargs),
                                     spin_stream(20.0))
    assert spinning_final > 0.3, spinning_final   # a turning ring keeps the learned correction

    _, still_final = _corrections(PnpActorBridge(policy_fn=pushy, base_lead="ring_track", **kwargs),
                                  spin_stream(0.0))
    assert still_final == 0.0, still_final        # a still plate drops it, once the dwell has elapsed
