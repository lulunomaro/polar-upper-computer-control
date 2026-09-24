"""Two incompatible autoaim RL lines live in this repo; do not train the wrong one (goal section 37).

Both call their artefact "actor" and both have a doc describing the current delivery, so the cheapest way
to waste a training run is to pick the wrong one.  The interfaces differ enough to be checked mechanically:

    twin line            exports/actor.onnx                     obs[.,21] + hidden_in[1,.,128]
                                                                 -> aim_mean[.,3] + fire_logit + hidden_out
    isaac/autoaim line   deploy/autoaim_actor_isaac_rl_v13.onnx  obs[.,250] -> action[.,3]     (no memory)

The goal's section 4 ("recurrent PPO, hit-point correction plus fire") and section 37
(checkpoints/best_actor.pt + exports/actor.onnx) both point at the twin line, which is the one
docs/RETRAIN_PLAN_20260924.md plans a run for.
"""

from __future__ import annotations

from pathlib import Path

import onnxruntime as ort
import pytest

ROOT = Path(__file__).resolve().parents[1]
TWIN = ROOT / "exports" / "actor.onnx"
ISAAC = ROOT / "deploy" / "autoaim_actor_isaac_rl_v13.onnx"


def _io(path):
    session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
    return ({i.name: i.shape for i in session.get_inputs()},
            {o.name: o.shape for o in session.get_outputs()})


def _dim(tensor_shape, index):
    dim = tensor_shape[index]
    return dim if isinstance(dim, (int, str)) else (dim.dim_value or dim.dim_param)


def test_the_twin_line_is_the_recurrent_hit_point_actor():
    if not TWIN.exists():
        pytest.skip("twin delivery not present")
    ins, outs = _io(TWIN)
    assert "obs" in ins and "hidden_in" in ins
    assert _dim(ins["obs"], 0) == "batch" and _dim(ins["obs"], 1) == 21
    assert _dim(ins["hidden_in"], 0) == 1 and _dim(ins["hidden_in"], 2) == 128
    # the correction plus a separate fire logit, and the hidden state comes back out
    assert _dim(outs["aim_mean"], 1) == 3
    assert "fire_logit" in outs and "hidden_out" in outs


def test_the_isaac_line_is_a_memoryless_250_to_3_actor():
    if not ISAAC.exists():
        pytest.skip("isaac-line delivery not present")
    ins, outs = _io(ISAAC)
    assert _dim(ins["obs"], 1) == 250
    assert _dim(outs["action"], 1) == 3
    assert "hidden_in" not in ins and "hidden_out" not in outs


def test_the_two_deliveries_are_different_files():
    assert TWIN.resolve() != ISAAC.resolve()
    assert TWIN.read_bytes() != ISAAC.read_bytes()