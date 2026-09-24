"""Stage 1 on the robot is "the RL runs, the traditional chain drives, everything is logged" (goal 27).

The three pieces existed and were unit-tested apart -- the bridge's field mapping, ShadowRecord, the
logger and summarise -- but nothing had ever run them together, and the seam is a dict of string keys
being splatted into a dataclass: rename a field on either side and the failure only shows up on the
robot, on the night of the trial.  This drives a whole shadow run and reads it back.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from deployment.njust_frame import AIM_POINTS, N_STATE, NjustFrame, selected_sample   # noqa: E402
from deployment.pnp_bridge import PnpActorBridge, command_to_shadow_fields            # noqa: E402
from deployment.shadow_mode import ShadowLogger, ShadowRecord, summarise              # noqa: E402

RING_R = 0.3205


def _frame(distance: float, capture_t: float, control: bool = True) -> NjustFrame:
    centre = np.array([distance, 0.0, 0.0])
    state = np.zeros(N_STATE)
    state[:3] = centre
    points = [[centre[0] + RING_R * math.cos(math.pi + k * math.pi / 2.0),
               centre[1] + RING_R * math.sin(math.pi + k * math.pi / 2.0), 0.0]
              for k in range(AIM_POINTS)]
    return NjustFrame(state=state, points=np.asarray(points), control=control, shoot=control,
                      capture_t=capture_t)


def test_a_shadow_run_round_trips_through_the_recorder(tmp_path):
    bridge = PnpActorBridge(policy_fn=lambda obs, hidden: (np.zeros(3), 1.0, hidden),
                            base_lead="ring_track")
    log_path = tmp_path / "shadow.jsonl"
    ticks = 120
    with ShadowLogger(log_path, flush_every=1) as logger:
        for tick in range(ticks):
            t = tick * 0.01
            sample = selected_sample(_frame(4.0, t)) if tick % 3 == 0 else None
            command = bridge.step(t, sample, yaw=0.0, pitch=0.02)
            fields = command_to_shadow_fields(t, sample, command,
                                              traditional_yaw=0.0, traditional_pitch=0.025,
                                              traditional_fire=False)
            record = ShadowRecord(**fields)          # the seam: keys must be field names
            logger.log(record)
    assert logger.records_written == ticks

    summary = summarise(log_path)
    assert summary["records"] == ticks
    # the traditional chain drives nothing here, so the two disagree by exactly what we passed in
    assert summary["mean_pitch_difference_deg"] > 0.0
    assert 0.0 <= summary["fire_disagreement_frac"] <= 1.0
    assert 0.0 <= summary["within_tolerance_frac"] <= 1.0
    assert math.isfinite(summary["mean_correction_m"])
    assert math.isfinite(summary["mean_rl_step_rad"])
    # no ground truth was logged, so the prediction-error numbers must say so instead of reading 0
    assert summary["prediction_error_rows"] == 0
    assert math.isnan(summary["prediction_error_m_mean"])
    assert summary["disagreement_rows"] == 0
    assert math.isnan(summary["disagreement_m_mean"])


def test_the_recorder_cannot_actuate_anything():
    """Shadow mode is safe by construction, not by a flag someone has to remember to set."""

    for name in ("publish", "command", "act", "send"):
        assert not hasattr(ShadowLogger, name), name
        assert not hasattr(ShadowRecord, name), name


def test_a_shadow_row_carries_both_systems_predicted_points(tmp_path):
    """Goal 27 asks where each system thought the target would be, not just the RL residual."""

    bridge = PnpActorBridge(policy_fn=lambda obs, hidden: (np.zeros(3), 1.0, hidden),
                            base_lead="ring_track")
    sample = selected_sample(_frame(5.0, 0.0))
    command = bridge.step(0.0, sample, yaw=0.0, pitch=0.0)
    fields = command_to_shadow_fields(0.0, sample, command, 0.01, 0.02, True)
    record = ShadowRecord(**fields)
    assert math.isfinite(record.rl_hit_x) and math.isfinite(record.rl_hit_z)
    assert record.rl_fire == command.fire and record.traditional_fire is True
    # the residual is the actor's delta, bounded by the exported contract
    assert abs(record.rl_dx) <= 0.5 and abs(record.rl_dz) <= 0.5
