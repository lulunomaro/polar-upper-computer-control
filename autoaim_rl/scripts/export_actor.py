"""Export the trained checkpoint to ONNX with its GRU hidden state (goal §25).

    python scripts/export_actor.py --checkpoint checkpoints/best_actor.pt --out exports/actor.onnx
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import torch

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from policies.export import export_actor_onnx          # noqa: E402
from policies.networks import NetworkCfg, RecurrentActorCritic  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", default=str(ROOT / "checkpoints" / "best_actor.pt"))
    ap.add_argument("--out", default=str(ROOT / "exports" / "actor.onnx"))
    ap.add_argument("--base_lead", default=None,
                    help="the base the actor corrects (goal 0.15).  Defaults to the checkpoint's own task "
                         "record; pass it explicitly for a checkpoint written before that record existed "
                         "(the delivered one).  It is written into the ONNX sidecar so the deployment "
                         "bridge can refuse to run the actor on a different base.")
    args = ap.parse_args(argv)
    payload = torch.load(args.checkpoint, map_location="cpu", weights_only=False)
    base_lead = args.base_lead
    if base_lead is None:
        task = payload.get("task") if isinstance(payload.get("task"), dict) else {}
        base_lead = task.get("base_lead", "")
    net_cfg = NetworkCfg(**payload["network"])
    policy = RecurrentActorCritic(net_cfg)
    policy.load_state_dict(payload["policy"])
    metadata = export_actor_onnx(policy, args.out, base_lead=base_lead)
    metadata["checkpoint"] = args.checkpoint
    if not metadata.get("base_lead"):
        print("[export] WARNING: no base_lead recorded (checkpoint predates the task record and "
              "--base_lead was not passed): the deployment bridge will not be able to verify it")
    Path(args.out).with_suffix(".json").write_text(json.dumps(metadata, indent=2) + "\n",
                                                   encoding="utf8")
    print("[export] " + json.dumps({k: metadata[k] for k in
                                    ("obs_dim", "hidden_size", "within_tolerance",
                                     "aim_mean_max_abs_error", "critic_included")}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
