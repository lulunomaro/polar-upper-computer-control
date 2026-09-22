"""Diagnostic: what does the pretrained detector actually output on the Isaac renders?"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

THIS = Path(__file__).resolve().parent
REPO = THIS.parents[1]
sys.path.insert(0, str(THIS))

COLOURS = ["blue", "red", "dark", "mix"]


def main() -> None:
    import onnxruntime as ort

    calib = Path(sys.argv[1] if len(sys.argv) > 1 else REPO / "docs" / "_yolo_calib")
    model = sys.argv[2] if len(sys.argv) > 2 else str(
        REPO / "refs" / "rmcs_auto_aim_v2" / "models" / "shenzhen-0708.onnx")
    recs = json.loads((calib / "ground_truth.json").read_text(encoding="utf8"))
    sess = ort.InferenceSession(model, providers=["CPUExecutionProvider"])
    name = sess.get_inputs()[0].name
    for rec in recs:
        img = np.load(calib / "images" / f"{rec['tag']}.npy")[..., :3]
        bgr = img[..., ::-1].astype(np.float32) / 255.0
        out = sess.run(None, {name: np.transpose(bgr, (2, 0, 1))[None]})[0][0]
        conf = 1.0 / (1.0 + np.exp(-out[:, 8]))
        gt = [(round(p["u_px"]), round(p["v_px"]), round(p["width_px"], 1))
              for p in rec["plates"]]
        print(f"--- {rec['tag']}  GT centres (u,v,w px): {gt}")
        print(f"    max conf {conf.max():.3f}  |  #conf>0.05 {int((conf > 0.05).sum())}")
        for i in conf.argsort()[::-1][:4]:
            c = out[i, :8].reshape(4, 2)
            cen = c.mean(0)
            print(f"    conf {conf[i]:.3f} centre ({cen[0]:6.1f},{cen[1]:6.1f}) "
                  f"box {np.ptp(c[:, 0]):5.1f}x{np.ptp(c[:, 1]):5.1f} "
                  f"colour {COLOURS[int(np.argmax(out[i, 9:13]))]}")


if __name__ == "__main__":
    main()
