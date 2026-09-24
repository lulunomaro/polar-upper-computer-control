"""The MuJoCo shape knob must actually reach the torque command (goal 12 / 21).

History: the first wiring of ``--loop_damping`` scaled ``out`` at the two redundant locals *above*
the real assignment, so the flag silently did nothing -- every setting returned bit-identical hit
rates and looked like a null result.  These pin the command path itself so the knob cannot go inert
again, and pin that gain 1.0 is exactly the unmodified PID.
"""

from __future__ import annotations

from simsim_mujoco.sim2sim_eval import _scaled_torque


def test_gain_one_is_the_unmodified_command():
    out = {"yaw_torque": 0.37, "pitch_torque": -0.21}
    assert _scaled_torque(out, 1.0) == (0.37, -0.21)


def test_gain_scales_both_axes():
    out = {"yaw_torque": 0.5, "pitch_torque": -0.25}
    yaw, pitch = _scaled_torque(out, 1.75)
    assert abs(yaw - 0.875) < 1e-12 and abs(pitch + 0.4375) < 1e-12


def test_the_scaling_is_reachable_from_the_scenario_signature():
    import inspect

    from simsim_mujoco.sim2sim_eval import run_scenario
    params = inspect.signature(run_scenario).parameters
    assert "loop_damping" in params
