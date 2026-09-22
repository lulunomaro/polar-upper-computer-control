r"""Score a *pretrained* RM armour detector on the Isaac renders (step 2 of plan A).

The model is fed exactly the way the reference stack feeds it (see
refs/rmcs_auto_aim_v2/src/module/detector/models/shenzhen.hpp): the tensor is NHWC uint8 **BGR**,
because the model itself converts BGR->RGB and scales by 1/255.  The output is (1, 25200, 22) =
8 corner coords + 1 confidence (sigmoid) + 4 colour + 9 genre, with corners in the 640x640
letterboxed input space.

Matching the detections against the renders' ground truth gives the table we actually want:
detection rate and centre error versus distance.

    .venv-isaaclab\Scripts\python.exe isaac\autoaim\calib_yolo_detector.py --calib docs\_yolo_calib
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

THIS = Path(__file__).resolve().parent
REPO = THIS.parents[1]
sys.path.insert(0, str(THIS))

COLOURS = ["blue", "red", "dark", "mix"]
GENRES = ["sentry", "hero", "engineer", "infantry_3", "infantry_4", "infantry_5", "outpost",
          "base_small", "base_large"]


def sigmoid(x: np.ndarray) -> np.ndarray:
    return 1.0 / (1.0 + np.exp(-x))


def nms(boxes: np.ndarray, scores: np.ndarray, thr: float) -> list[int]:
    order = scores.argsort()[::-1]
    keep: list[int] = []
    while order.size > 0:
        i = int(order[0])
        keep.append(i)
        if order.size == 1:
            break
        rest = order[1:]
        x1 = np.maximum(boxes[i, 0], boxes[rest, 0])
        y1 = np.maximum(boxes[i, 1], boxes[rest, 1])
        x2 = np.minimum(boxes[i, 2], boxes[rest, 2])
        y2 = np.minimum(boxes[i, 3], boxes[rest, 3])
        inter = np.clip(x2 - x1, 0, None) * np.clip(y2 - y1, 0, None)
        area_i = (boxes[i, 2] - boxes[i, 0]) * (boxes[i, 3] - boxes[i, 1])
        area_r = (boxes[rest, 2] - boxes[rest, 0]) * (boxes[rest, 3] - boxes[rest, 1])
        iou = inter / np.maximum(area_i + area_r - inter, 1e-6)
        order = rest[iou <= thr]
    return keep


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--calib", default=str(REPO / "docs" / "_yolo_calib"))
    ap.add_argument("--model", default=str(REPO / "refs" / "rmcs_auto_aim_v2" / "models"
                                           / "shenzhen-0708.onnx"))
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--nms", type=float, default=0.45)
    args = ap.parse_args()

    import onnxruntime as ort

    calib = Path(args.calib)
    records = json.loads((calib / "ground_truth.json").read_text(encoding="utf8"))
    sess = ort.InferenceSession(args.model, providers=["CPUExecutionProvider"])
    in_name = sess.get_inputs()[0].name
    print(f"[calib] {Path(args.model).name} input {sess.get_inputs()[0].shape} "
          f"conf>{args.conf} nms{args.nms}")

    per_distance: dict[float, dict] = {}
    for rec in records:
        img = np.load(calib / "images" / f"{rec['tag']}.npy")[..., :3]
        bgr = img[..., ::-1].astype(np.float32) / 255.0
        tensor = np.transpose(bgr, (2, 0, 1))[None]
        out = sess.run(None, {in_name: tensor})[0][0]
        conf = sigmoid(out[:, 8])
        cand = np.where(conf > args.conf)[0]
        dets = []
        if cand.size:
            corners = out[cand][:, :8].reshape(-1, 4, 2)
            centres = corners.mean(axis=1)
            boxes = np.stack([corners[:, :, 0].min(1), corners[:, :, 1].min(1),
                              corners[:, :, 0].max(1), corners[:, :, 1].max(1)], axis=1)
            for k in nms(boxes, conf[cand], args.nms):
                idx = int(cand[k])
                dets.append({
                    "u": float(centres[k, 0]), "v": float(centres[k, 1]),
                    "w": float(boxes[k, 2] - boxes[k, 0]),
                    "conf": float(conf[idx]),
                    "colour": COLOURS[int(np.argmax(out[idx, 9:13]))],
                    "genre": GENRES[int(np.argmax(out[idx, 13:22]))],
                })
        matched, err_px, err_mrad = 0, [], []
        for plate in rec["plates"]:
            if not dets:
                break
            dist = [np.hypot(d["u"] - plate["u_px"], d["v"] - plate["v_px"]) for d in dets]
            j = int(np.argmin(dist))
            if dist[j] < 0.75 * max(plate["width_px"], 12.0):
                matched += 1
                err_px.append(dist[j])
                err_mrad.append(float(dist[j] / rec["f_px"]) * 1000.0)
                dets.pop(j)
        agg = per_distance.setdefault(rec["distance_m"],
                                     {"plates": 0, "matched": 0, "fp": 0, "px": [], "mrad": [],
                                      "conf": []})
        agg["plates"] += len(rec["plates"])
        agg["matched"] += matched
        agg["fp"] += len(dets)
        agg["px"] += err_px
        agg["mrad"] += err_mrad
        if matched:
            agg["conf"].append(float(np.mean([d["conf"] for d in dets])) if dets else 0.0)

    print(f"{'distance':>9s} {'plates':>7s} {'detected':>9s} {'rate':>7s} {'false_pos':>10s} "
          f"{'err_px':>8s} {'err_mrad':>9s}")
    for dist in sorted(per_distance):
        a = per_distance[dist]
        rate = a["matched"] / max(a["plates"], 1)
        px = float(np.mean(a["px"])) if a["px"] else float("nan")
        mrad = float(np.mean(a["mrad"])) if a["mrad"] else float("nan")
        print(f"{dist:9.1f} {a['plates']:7d} {a['matched']:9d} {rate:7.3f} {a['fp']:10d} "
              f"{px:8.1f} {mrad:9.1f}")


if __name__ == "__main__":
    main()
