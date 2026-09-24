"""The elevation trim is a deployment-side knob: default must be exactly zero (goal 22 / 30).

Rationale for keeping it: the plant-shape collapse is an elevation bias (-2 deg recovers 3.3x in the
sharp-plant failure mode), while the same trim is fatal in the delivered configuration (0.526 -> 0.017
at -1 deg), so the knob is worth having for field triage but must never change a measurement by default.
"""

from __future__ import annotations

import inspect

from simsim_mujoco.sim2sim_eval import run_scenario


def test_elevation_trim_defaults_to_zero():
    params = inspect.signature(run_scenario).parameters
    assert "elevation_trim_deg" in params
    assert float(params["elevation_trim_deg"].default) == 0.0


def test_trim_is_applied_to_the_pitch_reference_and_the_gate():
    src = inspect.getsource(run_scenario)
    assert "ref_pitch = solution.pitch + math.radians(elevation_trim_deg)" in src
    # the gate must compare against the trimmed reference, else a trimmed shot is gated out
    assert "math.cos(ref_pitch)" in src and "math.sin(ref_pitch)" in src

