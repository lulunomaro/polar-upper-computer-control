"""One number, three places: what training clamps to, what the robot enforces, what the artefact says.

The hit-point correction limit is 0.5 m.  The environment clamps the actor's delta to it while training
(``ChainVecCfg.max_hit_correction_m``), the deployment safety layer enforces it from
``configs/deployment.yaml``, and the exported sidecar announces it in ``action_note`` (read back by
``ActorMeta``).  They agree today -- measured 2026-09-25 -- and this file is what keeps them agreeing,
because a robot that clamps a different amount than the policy was trained with is a different task.

Also removed here: ``pnp_bridge.MAX_CORRECTION_M``, a module constant that looked like the authority and
was referenced nowhere -- the enforcement is the safety wrapper's, driven by the yaml.
"""

from __future__ import annotations

import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.config import load_config                                     # noqa: E402
from deployment import pnp_bridge                                          # noqa: E402
from deployment.onnx_runtime import ActorMeta                              # noqa: E402
from deployment.pnp_bridge import PnpActorBridge, PlateSample              # noqa: E402
from deployment.safety import SafetyWrapper, load_limits                   # noqa: E402
from gimbal_lab.envs.chain_vec_env import ChainVecCfg                      # noqa: E402

PLATE = np.array([5.0, 0.0, 0.35])


def _bridge(delta, safety=None):
    return PnpActorBridge(policy_fn=lambda obs, hidden: (np.asarray(delta, dtype=float), 1.0, hidden),
                          base_lead="ring_track", safety=safety)


def test_the_three_live_sources_carry_the_same_limit():
    enforced = load_limits().max_hit_correction_m
    trained = ChainVecCfg().max_hit_correction_m
    announced = ActorMeta.load(ROOT / "exports" / "actor.onnx").max_correction_m
    assert enforced == trained == announced, (enforced, trained, announced)
    # and the sidecar's prose says the same number, so a reader of the artefact is not misled
    assert f"+/-{enforced} m" in json.loads((ROOT / "exports" / "actor.json")
                                            .read_text(encoding="utf8"))["action_note"]


def test_the_bridge_clamps_to_the_configured_limit_not_to_a_constant():
    """Feed a 5 m correction: the command must come back at the yaml's limit, and a different config
    must move it, which is what proves the limit is enforced from the config."""

    yaml_limit = float(load_config("deployment")["safety"]["max_hit_point_correction_m"])
    command = _bridge([5.0, -5.0, 2.0]).step(1.0, PlateSample(PLATE, 3.14159, 0.9, 1.0),
                                             yaw=0.0, pitch=0.0)
    assert np.allclose(command.delta, [yaml_limit, -yaml_limit, yaml_limit], atol=1e-9)

    tighter = SafetyWrapper(load_limits({"safety": {"max_hit_point_correction_m": 0.2}}))
    command = _bridge([5.0, -5.0, 2.0], safety=tighter).step(
        1.0, PlateSample(PLATE, 3.14159, 0.9, 1.0), yaw=0.0, pitch=0.0)
    assert np.allclose(command.delta, [0.2, -0.2, 0.2], atol=1e-9)


def test_a_nonfinite_action_becomes_a_zero_correction_and_a_fallback():
    """The yaml's ``nan_inf_action: reject_zero_output``, exercised rather than quoted."""

    command = _bridge([float("nan"), 0.0, 0.0]).step(
        1.0, PlateSample(PLATE, 3.14159, 0.9, 1.0), yaw=0.0, pitch=0.0)
    assert np.allclose(command.delta, 0.0)
    assert command.reason == "fallback"
    assert command.fire is False


def test_the_dead_constant_stays_dead():
    """It read like the authority for the limit and was used by nothing."""

    assert not hasattr(pnp_bridge, "MAX_CORRECTION_M")
