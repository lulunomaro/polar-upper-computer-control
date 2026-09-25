"""Goal §30's field tuning has to reach the twin line's robot, not just the other pipeline.

`sim2real/autoaim_pipeline.py` consumes `FieldTuning`/`TuningFile` (hot reload included); the twin line's
node built its bridge with `onnx_path` alone, so every knob a range session adjusts -- bullet speed, lead
time scale, policy rate scale, aim bias, trigger cooldown and angle tolerance -- was inert on the delivered
line while the docs advertised them (`AUTOAIM_FIELD_TUNING.md`).  These tests pin the wiring and each knob's
effect, using a real `TuningFile` so the hot-reload path is the one exercised.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from deployment.pnp_bridge import PlateSample, PnpActorBridge                 # noqa: E402
from sim2real.autoaim_tuning import FieldTuning, TuningFile                    # noqa: E402

NODE = ROOT / "nuc_bringup" / "rl_autoaim_node_twin.py"


def _pushy(obs, hidden):
    return np.array([0.3, 0.0, 0.0]), 5.0, hidden


def _plate(x: float = 4.703, t: float = 0.0) -> PlateSample:
    return PlateSample(position=np.array([x, 0.0, 0.35]), armor_yaw=math.pi, confidence=1.0,
                       capture_t=t)


def _bridge(store=None) -> PnpActorBridge:
    return PnpActorBridge(policy_fn=_pushy, base_lead="ring_track", tuning=store)


def _settle(bridge, ticks=6, dt=0.02):
    cmd = None
    yaw = pitch = 0.0
    for k in range(ticks):
        cmd = bridge.step(dt * (k + 1), _plate(t=dt * k), yaw, pitch)
        yaw, pitch = cmd.yaw_ref, cmd.pitch_ref
    return cmd


def test_the_node_reads_the_deployment_tuning():
    src = NODE.read_text(encoding="utf8")
    assert "deployment_field_tuning()" in src and "tuning=" in src


def test_without_a_source_every_knob_stays_neutral():
    bridge = _bridge()
    assert (bridge.lead_time_scale, bridge.policy_rate_scale) == (1.0, 1.0)
    assert (bridge.aim_bias_yaw_rad, bridge.aim_bias_pitch_rad) == (0.0, 0.0)


def test_the_policy_rate_scale_scales_the_correction():
    base = _bridge()
    tuned = _bridge(FieldTuning(policy_rate_scale=0.5))
    a, b = _settle(base), _settle(tuned)
    assert float(np.abs(b.delta).max()) == float(np.abs(a.delta).max()) * 0.5


def _spin_run(bridge, ticks=8, dt=0.03):
    cmd = None
    for k in range(ticks):
        t = dt * k
        angle = 6.0 * t                      # a fast ring: the lead is a real distance
        pos = np.array([5.0 + 0.32 * math.cos(angle), 0.32 * math.sin(angle), 0.35])
        cmd = bridge.step(t, PlateSample(pos, angle, 0.7, t), yaw=0.0, pitch=0.03)
    return cmd


def test_the_lead_time_scale_moves_the_predicted_point():
    """On a *stationary* plate the lead is ~0, so this needs a spinning target to show anything."""

    base = _bridge(FieldTuning())
    tuned = _bridge(FieldTuning(lead_time_scale=1.5))
    a, b = _spin_run(base), _spin_run(tuned)
    moved = float(np.linalg.norm(np.asarray(b.hit_point, dtype=float)
                                 - np.asarray(a.hit_point, dtype=float)))
    assert moved > 0.01, moved


def test_the_aim_bias_shifts_the_commanded_reference():
    base = _bridge()
    tuned = _bridge(FieldTuning(aim_bias_yaw_deg=1.0, aim_bias_pitch_deg=-0.5))
    a, b = _settle(base), _settle(tuned)
    assert abs((b.yaw_ref - a.yaw_ref) - math.radians(1.0)) < 1e-9
    assert abs((b.pitch_ref - a.pitch_ref) - math.radians(-0.5)) < 1e-9


def test_the_file_is_hot_reloaded(tmp_path):
    path = tmp_path / "tuning.json"
    store = TuningFile(path, FieldTuning())
    bridge = _bridge(store)
    before = _settle(bridge)
    store.set(aim_bias_yaw_deg=0.4)
    after = _settle(PnpActorBridge(policy_fn=_pushy, base_lead="ring_track", tuning=store))
    assert abs((after.yaw_ref - before.yaw_ref) - math.radians(0.4)) < 1e-9


def test_the_trigger_tolerance_is_adopted():
    strict = _bridge(FieldTuning(fire_angle_tol_deg=0.2))
    loose = _bridge(FieldTuning(fire_angle_tol_deg=5.0))
    assert strict.safety.limits.fire.max_aim_error_deg == 0.2
    assert loose.safety.limits.fire.max_aim_error_deg == 5.0
    assert strict.safety.limits.fire.cooldown_s == loose.safety.limits.fire.cooldown_s
