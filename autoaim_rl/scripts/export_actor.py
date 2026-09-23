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
    args = ap.parse_args(argv)
    payload = torch.load(args.checkpoint, map_location="cpu", weights_only=False)
    net_cfg = NetworkCfg(**payload["network"])
    policy = RecurrentActorCritic(net_cfg)
    policy.load_state_dict(payload["policy"])
    metadata = export_actor_onnx(policy, args.out)
    metadata["checkpoint"] = args.checkpoint
    Path(args.out).with_suffix(".json").write_text(json.dumps(metadata, indent=2) + "\n",
                                                   encoding="utf8")
    print("[export] " + json.dumps({k: metadata[k] for k in
                                    ("obs_dim", "hidden_size", "within_tolerance",
                                     "aim_mean_max_abs_error", "critic_included")}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
