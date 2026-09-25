"""The real-condition scenarios have to sit *inside* the deployment chain.

`scripts/eval_real_conditions.py` scores the policy under the conditions the NUC logs measured (camera
latency, usable-frame rates, 0.9 s outages, the spurious-target model, the identified gimbal bandwidth).
Those are sensor/plant questions, so scoring them without the chain the robot runs would mix a sensor
question with a policy one -- the mismatch this workstream kept finding between entry points.  The scenario
builder now merges the chain underneath the scenario overrides.
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from eval_real_conditions import scenario_cfg          # noqa: E402

CHAIN = {"static_gate_omega": 0.5, "static_gate_dwell_s": 0.2, "static_gate_estimator": "id",
         "command_period_s": (0.05, 0.05), "cmd_latency_s": (0.02, 0.02), "ballistic_envelope": True}


def test_the_chain_reaches_every_scenario():
    cfg = scenario_cfg({"dropout_p": 0.60}, CHAIN, "ring_track", 10.0, 200)
    assert cfg.static_gate_omega == 0.5
    assert cfg.static_gate_estimator == "id"
    assert cfg.command_period_s == (0.05, 0.05)
    assert cfg.cmd_latency_s == (0.02, 0.02)
    assert cfg.ballistic_envelope is True
    # ...and the scenario's own condition survives the merge
    assert cfg.dropout_p == 0.60
    assert cfg.spin_rad_s == (10.0, 10.0)
    assert cfg.base_lead == "ring_track"


def test_a_scenario_can_still_pin_an_axis_the_chain_sets():
    cfg = scenario_cfg({"static_gate_omega": None}, CHAIN, "ring_track", 0.0, 200)
    assert cfg.static_gate_omega is None, "the scenario override must win"
