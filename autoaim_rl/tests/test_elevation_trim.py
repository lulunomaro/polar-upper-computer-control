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
    # The gate must compare against the trimmed reference, else a trimmed shot is gated out.  Since
    # 2026-09-26 the command path (goal §11) may hold or delay that reference, so the gate reads
    # `cmd_pitch` -- which is the trimmed reference or an older one, i.e. the trim has to enter the
    # command history rather than bypass it.
    assert "cmd_history.append((solution.yaw, ref_pitch))" in src
    assert "math.cos(cmd_pitch)" in src and "math.sin(cmd_pitch)" in src


def test_the_trim_survives_the_command_path_in_a_real_run():
    """A behavioural guard: a trimmed, held command must still open the gate (a source check cannot see
    a loop that never fires)."""

    from simsim_mujoco.sim2sim_eval import BaselinePolicy

    result = run_scenario(0.0, BaselinePolicy(), seconds=1.0, camera_hz=30.0, seed=0,
                          base_lead="ring_track", distance_m=4.703, elevation_trim_deg=-2.0,
                          command_period_s=0.05, cmd_latency_s=0.02)
    assert int(result["shots"]) > 0, result

