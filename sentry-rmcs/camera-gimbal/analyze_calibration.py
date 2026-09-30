#!/usr/bin/env python3
"""Offline diagnostics for a passive axis recording; never changes robot parameters."""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np


def analyze(path):
    motors, counts, imu, attitude = {}, {}, [], []
    with path.open(encoding="utf-8-sig", newline="") as handle:
        for row in csv.DictReader(handle):
            t = float(row["elapsed_s"])
            if row["kind"] == "motor":
                key = (int(row["can_bus"]), int(row["motor_id"]))
                stats = counts.setdefault(key, [0, 0])
                stats[0] += 1
                valid = row["online"].lower() == "true" and math.isfinite(float(row["angle_rad"]))
                if valid:
                    stats[1] += 1
                    motors.setdefault(key, []).append([t, float(row["angle_rad"])])
            elif row["kind"] == "imu":
                imu.append([t, *[float(row[k]) for k in ("ax", "ay", "az", "gx", "gy", "gz")]])
            elif row["kind"] == "attitude":
                attitude.append([t, *[float(row[k]) for k in ("imu_yaw_rad", "imu_pitch_rad", "imu_roll_rad")]])
    if len(imu) < 50:
        raise ValueError("Insufficient IMU data")
    raw = np.array(imu)
    raw = raw[np.all(np.isfinite(raw), axis=1)]
    # Fixed bins suppress encoder quantization and permit comparable sensor traces.
    grid = np.arange(raw[0, 0], raw[-1, 0], 0.05)
    sensors = np.column_stack([np.interp(grid, raw[:, 0], raw[:, i]) for i in range(1, 7)])
    gyro = sensors[:, 3:] * (math.pi / 180) / (32768 / 2000)
    gyro -= np.median(gyro, axis=0)
    movement = np.linalg.norm(gyro, axis=1) > 0.04
    events = []
    indexes = np.flatnonzero(movement)
    if len(indexes):
        groups = np.split(indexes, np.where(np.diff(indexes) > 20)[0] + 1)
        for group in groups:
            if len(group) < 3:
                continue
            a, b = max(0, group[0] - 2), min(len(grid) - 1, group[-1] + 2)
            integral = ((gyro[a:b] + gyro[a + 1:b + 1]) * np.diff(grid[a:b + 1])[:, None] / 2).sum(axis=0)
            rms = np.sqrt(np.mean(gyro[a:b + 1] ** 2, axis=0))
            events.append({"start_s": float(grid[a]), "end_s": float(grid[b]),
                           "raw_gyro_integral_deg": np.degrees(integral).tolist(),
                           "raw_gyro_rms_rad_s": rms.tolist()})
    summary = {"duration_s": float(raw[-1, 0] - raw[0, 0]), "motors": [],
               "gyro_motion_events": events,
               "calibration_complete": False,
               "note": "Partial sensor evidence only; physical axis directions require the observed gesture and live motor feedback."}
    traces = {}
    for key, (total, online) in sorted(counts.items()):
        result = {"can_bus": key[0], "motor_id": key[1], "total_samples": total,
                  "online_samples": online, "online_fraction": online / total}
        data = motors.get(key, [])
        if len(data) >= 50:
            array = np.array(data)
            angles = np.unwrap(array[:, 1])
            trace = np.interp(grid, array[:, 0], angles)
            traces[key] = trace
            rate = np.gradient(trace, grid)
            valid = movement & (np.abs(rate) > 0.03)
            valid &= np.interp(grid, array[:, 0], np.diff(array[:, 0], prepend=array[0, 0])) < 0.1
            result["encoder_range_deg"] = math.degrees(float(angles.max() - angles.min()))
            result["start_angle_rad"] = float(np.median(angles[:50]))
            result["end_angle_rad"] = float(np.median(angles[-50:]))
            if np.count_nonzero(valid) >= 8:
                denominator = float(np.dot(rate[valid], rate[valid]))
                # Raw-board gyro vector per encoder angular velocity: sign and axis evidence.
                axis = (rate[valid, None] * gyro[valid]).sum(axis=0) / denominator
                dominant = int(np.argmax(np.abs(axis)))
                clean = valid & (np.abs(gyro[:, dominant]) >= 0.85 * np.linalg.norm(gyro, axis=1))
                # Exclude another physical axis moved at the same time; an absent
                # second encoder cannot support a two-axis fit.
                if np.count_nonzero(clean) >= 8:
                    valid = clean
                    denominator = float(np.dot(rate[valid], rate[valid]))
                    axis = (rate[valid, None] * gyro[valid]).sum(axis=0) / denominator
                residual = gyro[valid] - rate[valid, None] * axis
                result["raw_gyro_axis_per_encoder_rate"] = axis.tolist()
                result["fit_sample_count"] = int(valid.sum())
                result["fit_residual_rms_rad_s"] = np.sqrt((residual ** 2).mean(axis=0)).tolist()
                result["dominant_raw_axis"] = "XYZ"[int(np.argmax(np.abs(axis)))]
            for event in events:
                event.setdefault("encoder_delta_deg", {})[f"CAN{key[0]}_ID{key[1]}"] = math.degrees(float(
                    np.interp(event["end_s"], grid, trace) - np.interp(event["start_s"], grid, trace)))
        summary["motors"].append(result)
    return summary, grid, sensors, gyro, traces, np.array(attitude)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", type=Path)
    ap.add_argument("--output", type=Path, required=True)
    ap.add_argument("--plot", type=Path)
    args = ap.parse_args()
    summary, grid, sensors, gyro, traces, attitude = analyze(args.csv)
    args.output.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))
    if args.plot:
        try:
            import matplotlib
        except ImportError:
            print("Plot skipped: matplotlib unavailable; JSON diagnostics were saved.")
            return
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
        for key, trace in traces.items():
            axes[0].plot(grid, np.degrees(trace - trace[0]), label=f"CAN{key[0]} ID{key[1]}")
        axes[0].set_ylabel("Encoder change (deg)")
        axes[0].legend()
        for i, axis in enumerate("XYZ"):
            axes[1].plot(grid, gyro[:, i], label=f"Raw gyro {axis}")
        axes[1].set_ylabel("Angular rate (rad/s)")
        axes[1].legend()
        for i, axis in enumerate("XYZ"):
            axes[2].plot(grid, sensors[:, i] / (32768 / 6), label=f"Raw accel {axis}")
        axes[2].set_ylabel("Acceleration (g)")
        axes[2].set_xlabel("Recording time (s)")
        axes[2].legend()
        for ax in axes:
            ax.grid(alpha=0.3)
        fig.suptitle("Passive camera-gimbal calibration: pitch feedback absent")
        fig.tight_layout()
        fig.savefig(args.plot, dpi=150)


if __name__ == "__main__":
    main()
