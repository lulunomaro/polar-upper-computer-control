#!/usr/bin/env python3
"""On-NUC passive RTSP observer. Never publishes motor or target commands."""
import argparse
import csv
import json
from pathlib import Path
import time
import cv2
import numpy as np

def atomic_json(path, value):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(value), encoding="utf-8")
    tmp.replace(path)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--directory", required=True)
    ap.add_argument("--seconds", type=float, default=35)
    args = ap.parse_args()
    directory = Path(args.directory)
    directory.mkdir(parents=True, exist_ok=True)
    cv2.setNumThreads(1)
    cap = cv2.VideoCapture("rtsp://127.0.0.1:8554/autoaim", cv2.CAP_FFMPEG)
    if not cap.isOpened():
        raise RuntimeError("local camera RTSP unavailable")
    start = time.monotonic()
    reference, points = None, None
    frames, reset_id = 0, 0
    last_save = start
    invalid_since = start
    last_frame = None
    with (directory / "camera.csv").open("w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["arrival_monotonic_s", "frame", "reference_id", "dx_px", "dy_px",
                         "features", "inlier_fraction", "brightness", "valid"])
        try:
            while time.monotonic() - start < args.seconds:
                if (directory / "finished.stop").exists():
                    break
                ok, frame = cap.read()
                now = time.monotonic()
                if not ok:
                    raise RuntimeError("camera stream stopped")
                frame = cv2.resize(frame, (720, 540))
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                last_frame = frame
                brightness = float(gray.mean())
                # The last edge strip contains stream labels; avoid those stationary overlays.
                mask = np.zeros_like(gray)
                mask[40:-40, 30:-30] = 255
                if reference is None:
                    points = cv2.goodFeaturesToTrack(gray, 250, .012, 12, mask=mask)
                    if points is not None and len(points) >= 30:
                        reference = gray.copy()
                        reset_id += 1
                dx = dy = float("nan")
                count, fraction, valid = 0, 0.0, False
                if reference is not None:
                    moved, status, error = cv2.calcOpticalFlowPyrLK(
                        reference, gray, points, None, winSize=(21, 21), maxLevel=3)
                    good = status.reshape(-1).astype(bool) & (error.reshape(-1) < 15)
                    original, current = points[good, 0], moved[good, 0]
                    count = len(original)
                    if count >= 30:
                        matrix, inliers = cv2.estimateAffinePartial2D(
                            original, current, method=cv2.RANSAC, ransacReprojThreshold=1.5)
                        if matrix is not None:
                            fraction = float(inliers.mean())
                            center = np.array([360., 270., 1.])
                            dx, dy = map(float, matrix @ center - center[:2])
                            scale = float(np.hypot(matrix[0, 0], matrix[0, 1]))
                            reliable = original[inliers.reshape(-1).astype(bool)]
                            occupied = set(zip((reliable[:, 0] // 180).astype(int),
                                               (reliable[:, 1] // 135).astype(int)))
                            valid = (fraction >= .6 and len(reliable) >= 30 and .97 < scale < 1.03
                                     and len(occupied) >= 4 and 8 < brightness < 245)
                frames += 1
                if valid:
                    invalid_since = now
                elif now - invalid_since > 1.0:
                    try:
                        running = json.loads((Path(__file__).resolve().parent / "data/automatic_state.json").read_text()).get("running", False)
                    except (OSError, ValueError):
                        running = False
                    if not running:
                        reference, points = None, None
                        invalid_since = now
                writer.writerow([now, frames, reset_id, dx, dy, count, fraction, brightness, int(valid)])
                handle.flush()
                atomic_json(directory / "camera_status.json", {
                    "arrival_monotonic_s": now, "valid": bool(valid), "frame": frames,
                    "features": count, "inlier_fraction": fraction,
                    "brightness": brightness,
                    "reference_id": reset_id,
                    "dx_px": dx if np.isfinite(dx) else None,
                    "dy_px": dy if np.isfinite(dy) else None,
                    "timestamp_kind": "decoded_frame_arrival_not_exposure"})
                if frames == 1 or now - last_save >= 5:
                    cv2.imwrite(str(directory / f"camera_{frames:05d}.jpg"), frame)
                    last_save = now
        finally:
            cap.release()
            if last_frame is not None:
                cv2.imwrite(str(directory / "camera_last.jpg"), last_frame)
            atomic_json(directory / "camera_done.json", {"frames": frames,
                "duration_s": time.monotonic() - start, "outputs_controlled": False})
    print(f"Camera observer: {frames} frames", flush=True)

if __name__ == "__main__":
    main()
