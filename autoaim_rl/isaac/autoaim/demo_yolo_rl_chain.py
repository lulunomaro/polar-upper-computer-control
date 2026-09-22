r"""Run the whole YOLO + RL chain once, for real: image -> detector -> PnP -> tracker -> policy.

    .venv-isaaclab\Scripts\python.exe isaac\autoaim\demo_yolo_rl_chain.py ^
        --image docs\_yolo_calib\images\d5.0_s000.npy

Uses the *pretrained* detector from the reference repo (no training of its own) and the shipped
policy ONNX.  On the Isaac renders the detector is known to fire on background edges rather than on
the plates (see docs/AUTOAIM_ACCEPTANCE_20260922.md, "域差距"), so expect junk detections here --
the point of this script is that the plumbing (letterbox, decode, NMS, PnP, association, 250-dim
packet, policy, safety gates) executes end to end on real artefacts.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "sim2real"))

from autoaim_pipeline import AutoAimPipeline  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", default=str(REPO / "docs" / "_yolo_calib" / "images"
                                           / "d5.0_s000.npy"))
    ap.add_argument("--detector", default=str(REPO / "refs" / "rmcs_auto_aim_v2" / "models"
                                              / "shenzhen-0708.onnx"))
    ap.add_argument("--policy", default=str(REPO / "deploy" / "autoaim_actor_isaac_rl_v10.onnx"))
    args = ap.parse_args()

    pipe = AutoAimPipeline(args.detector, args.policy)
    img_rgb = np.load(args.image)[..., :3]
    img_bgr = img_rgb[..., ::-1].copy()              # cameras/OpenCV hand us BGR
    for k in range(5):                               # a few control ticks
        cmd = pipe.update(img_bgr, t=0.02 * (k + 1), yaw=0.0, pitch=0.0)
    print(f"[chain] detections/frame={cmd.debug['detections']} tracking={cmd.tracking} "
          f"slots={cmd.slots_seen} omega={cmd.debug['omega']:+.3f} rad/s")
    print(f"[chain] command: yaw_rate={cmd.yaw_rate:+.3f} rad/s pitch_rate={cmd.pitch_rate:+.3f} "
          f"rad/s fire={cmd.fire}")


if __name__ == "__main__":
    main()
