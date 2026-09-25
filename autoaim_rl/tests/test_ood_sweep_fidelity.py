"""The section 23 sweep has to describe the same world as the section 19/22 entries.

Since 2026-09-26 those two entries score the deployment chain: the regime gate in both engines, and the
section 19 bundle also takes the measured command path (the NUC's 19-20 Hz hold plus transport) and the
ballistic envelope the bridge enforces.  The OOD sweep did not, which is the same "two different
questions" family the rest of this workstream keeps finding -- the latency axis in particular reads
optimistically when the actuator never sees a held command.

These tests pin the wiring, not the numbers: every axis cfg must carry the switches, and the default
(no fidelity) must stay the historical world so old reports stay comparable.
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import make_reports                                                       # noqa: E402

FIDELITY = {"static_gate_omega": 0.5, "static_gate_dwell_s": 0.2, "static_gate_estimator": "id",
            "command_period_s": (0.05, 0.05), "cmd_latency_s": (0.02, 0.02),
            "ballistic_envelope": True}


def _capture(monkeypatch) -> list:
    seen: list = []

    def fake_eval(policy, cfg):
        seen.append(cfg)
        return {"hit_rate": 1.0, "shots": 1.0, "hits": 1.0, "aim_error_deg": 0.0}

    monkeypatch.setattr(make_reports, "twin_eval", fake_eval)
    return seen


def test_every_ood_axis_carries_the_deployment_fidelity(monkeypatch):
    seen = _capture(monkeypatch)
    sweep = make_reports.ood_sweep(None, base_lead="ring_track", near_frac=0.0, far_frac=0.25,
                                   fidelity=FIDELITY)
    assert len(sweep) == len(seen) >= 9
    for cfg in seen:
        assert cfg.static_gate_omega == 0.5
        assert cfg.static_gate_dwell_s == 0.2
        assert cfg.static_gate_estimator == "id"
        assert cfg.command_period_s == (0.05, 0.05)
        assert cfg.cmd_latency_s == (0.02, 0.02)
        assert cfg.ballistic_envelope is True
        # the per-axis overrides and the training distribution must survive the merge
        assert cfg.base_lead == "ring_track"
        assert cfg.far_frac == 0.25


def test_without_the_fidelity_argument_the_sweep_is_the_historical_world(monkeypatch):
    seen = _capture(monkeypatch)
    make_reports.ood_sweep(None, base_lead="ring_track", near_frac=0.0, far_frac=0.25)
    assert seen
    for cfg in seen:
        assert cfg.static_gate_omega is None
        assert cfg.command_period_s == (0.0, 0.0)
        assert cfg.cmd_latency_s == (0.0, 0.0)
        assert cfg.ballistic_envelope is False


def test_the_sweep_still_presses_the_same_axes(monkeypatch):
    """The fidelity switches must not quietly drop or rename an axis: the section 23 gate reads them."""

    seen = _capture(monkeypatch)
    sweep = make_reports.ood_sweep(None, base_lead="ring_track", fidelity=FIDELITY)
    assert set(sweep) == {"in_distribution", "delay_90ms", "delay_120ms", "omega_22", "omega_25",
                          "omega_30", "depth_error_10pct", "depth_error_15pct", "near_0p8_1p2m",
                          "far_8_12m"}
