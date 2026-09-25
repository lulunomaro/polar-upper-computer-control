"""The deployment bridge must refuse to run the actor on a base its ONNX sidecar does not name (goal 0.15).

The actor emits a residual on top of the analytic base, so the base is part of the task -- the same defect
that made the evaluation-side tables wrong for hours would, on the robot, be a physically different control
law.  ``scripts/export_actor.py --base_lead`` records it in the sidecar, ``ActorMeta.verify_base`` compares,
and ``PnpActorBridge`` calls it at construction.
"""

from __future__ import annotations

import json
from pathlib import Path
import shutil
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from deployment.onnx_runtime import ActorMeta                        # noqa: E402
from deployment.pnp_bridge import PnpActorBridge                     # noqa: E402


def _external_weight_files(onnx: Path) -> list[str]:
    """What the graph itself asks for -- ``actor.onnx`` names the ``.onnx.data`` of the run it was exported
    from, so the file beside it is not necessarily named after it (goal §26)."""

    import onnx as _onnx

    model = _onnx.load(str(onnx), load_external_data=False)
    return sorted({entry.value for tensor in model.graph.initializer for entry in tensor.external_data
                   if entry.key == "location"})


def _sidecar_dir(tmp_path: Path, base_lead: str) -> Path:
    onnx = tmp_path / "actor.onnx"
    shutil.copyfile(ROOT / "exports" / "actor.onnx", onnx)
    # the delivered graph keeps its weights in an external-data file beside it: copy what it names
    for name in _external_weight_files(onnx):
        shutil.copyfile(ROOT / "exports" / name, tmp_path / name)
    sidecar = json.loads((ROOT / "exports" / "actor.json").read_text(encoding="utf8"))
    if base_lead:
        sidecar["base_lead"] = base_lead
    else:
        sidecar.pop("base_lead", None)
    onnx.with_suffix(".json").write_text(json.dumps(sidecar), encoding="utf8")
    return onnx


def test_the_delivered_sidecar_names_the_base_and_matches_the_bridge():
    meta = ActorMeta.load(ROOT / "exports" / "actor.json".replace(".json", ".onnx"))
    assert meta.base_lead == "ring_track"
    assert meta.verify_base("ring_track") is True
    with pytest.raises(ValueError):
        meta.verify_base("ring")


def test_a_mismatched_bridge_is_refused_at_construction(tmp_path):
    onnx = _sidecar_dir(tmp_path, "ring_track")
    PnpActorBridge(onnx, base_lead="ring_track")           # the matching case still builds
    with pytest.raises(ValueError) as excinfo:
        PnpActorBridge(onnx, base_lead="ring")
    assert "different task" in str(excinfo.value)


def test_a_sidecar_without_a_base_warns_but_does_not_refuse(tmp_path):
    """Archived exports predate the field; refusing them would make every archived arm undeployable."""

    onnx = _sidecar_dir(tmp_path, "")
    bridge = PnpActorBridge(onnx, base_lead="ring_track")
    assert bridge.base_lead == "ring_track"
