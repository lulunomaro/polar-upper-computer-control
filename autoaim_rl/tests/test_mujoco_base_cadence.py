"""The MuJoCo harness has to run the analytic base on every control tick, not only on camera frames.

Measured 2026-09-25: ``run_scenario`` reset ``lead`` to zeros whenever no new frame had arrived, so with a
30 Hz camera against a 100 Hz loop two of every three ticks commanded the gimbal to the *raw* plate
position with the policy's residual on top -- a base the actor was never trained against.  The twin coasts
its ring tracker on every tick (``ChainVecEnv._base_lead``) and so does the deployment bridge, so the
harness was the odd one out; with the base held, the 20 rad/s row (2 s, seeds 0-2, 5 m) went 0.293 -> 0.410.

These tests pin the coasting maths and the cadence without needing MuJoCo or an ONNX file.
"""

from __future__ import annotations

import ast
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / "simsim_mujoco"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from sim2sim_eval import _ring_track_lead      # noqa: E402

RADIUS = 0.3205


def test_the_ring_lead_coasts_between_frames():
    """A tracker parked on a plate must move the commanded point as time advances, with no new frame."""

    track = {"phase": 0.0, "omega": 20.0, "centre": np.array([5.0, 0.0, 1.0]), "t": 1.0, "init": True}
    position = np.array([5.0 + RADIUS, 0.0, 1.0])

    assert np.allclose(_ring_track_lead(track, 1.0, 0.0, position, RADIUS), 0.0, atol=1e-12)

    coasted = 20.0 * 0.01
    later = _ring_track_lead(track, 1.01, 0.0, position, RADIUS)
    expected = np.array([RADIUS * (np.cos(coasted) - 1.0), RADIUS * np.sin(coasted), 0.0])
    assert np.allclose(later, expected, atol=1e-12)
    assert float(np.linalg.norm(later)) > 0.05, "the coast has to be physical, not numerical dust"


def test_the_ring_lead_predicts_to_the_impact_time():
    """``flight`` advances the phase on top of the coast, exactly as the twin's base does."""

    track = {"phase": 0.5, "omega": 8.0, "centre": np.array([4.0, 1.0, 0.5]), "t": 2.0, "init": True}
    position = np.array([4.0 + RADIUS * np.cos(0.5), 1.0 + RADIUS * np.sin(0.5), 0.5])

    future = 0.5 + 8.0 * 0.2
    expected = np.array([RADIUS * (np.cos(future) - np.cos(0.5)),
                         RADIUS * (np.sin(future) - np.sin(0.5)), 0.0])
    assert np.allclose(_ring_track_lead(track, 2.0, 0.2, position, RADIUS), expected, atol=1e-12)


def test_run_scenario_calls_the_coasting_lead_outside_the_new_frame_branch():
    """The regression this file exists for: the lead must not sit inside ``if new_frame:``."""

    source = (ROOT / "simsim_mujoco" / "sim2sim_eval.py").read_text(encoding="utf8")
    module = ast.parse(source)
    function = next(node for node in module.body
                    if isinstance(node, ast.FunctionDef) and node.name == "run_scenario")
    branch = next(node for node in ast.walk(function)
                  if isinstance(node, ast.If) and isinstance(node.test, ast.Name)
                  and node.test.id == "new_frame")

    def calls_inside(node) -> list:
        return [call for call in ast.walk(node) if isinstance(call, ast.Call)
                and getattr(call.func, "id", "") == "_ring_track_lead"]

    assert not calls_inside(branch), "the coasting lead is evaluated only on new frames again"
    assert calls_inside(function), "run_scenario no longer evaluates the ring base at all"
