#!/usr/bin/env python3
"""Passive feedback capture; never publishes motor or controller commands."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sentry_msgs.msg import Attitude, DjiMotorStateArray, ImuSample

parser = argparse.ArgumentParser()
parser.add_argument("--seconds", type=float, default=6.0)
parser.add_argument("--output", required=True)
parser.add_argument("--stop-file", default="", help="Finish and summarize when this file appears")
args = parser.parse_args()
rclpy.init()
node = rclpy.create_node("camera_gimbal_passive_capture")
motor_samples, imu_samples, attitude_samples = {}, [], []
start = time.monotonic()
out = Path(args.output)
out.parent.mkdir(parents=True, exist_ok=True)
with out.open("w", newline="") as handle:
    writer = csv.writer(handle)
    writer.writerow(["elapsed_s", "kind", "can_bus", "motor_id", "online", "raw_ecd",
                     "angle_rad", "velocity_rad_s", "ax", "ay", "az", "gx", "gy", "gz",
                     "accel_timestamp_quarter_us", "gyro_timestamp_quarter_us",
                     "imu_yaw_rad", "imu_pitch_rad", "imu_roll_rad",
                     "gyro_x_rad_s", "gyro_y_rad_s", "gyro_z_rad_s"])

    def motors(msg):
        elapsed = time.monotonic() - start
        for m in msg.motors:
            if m.online:
                motor_samples.setdefault((m.can_bus, m.motor_id), []).append(m)
            writer.writerow([elapsed, "motor", m.can_bus, m.motor_id, m.online, m.raw_ecd,
                             m.angle, m.velocity])

    def imu(msg):
        elapsed = time.monotonic() - start
        imu_samples.append(msg)
        writer.writerow([elapsed, "imu", "", "", "", "", "", "", *msg.accel_raw,
                         *msg.gyro_raw, msg.accel_timestamp_quarter_us, msg.gyro_timestamp_quarter_us])

    def attitude(msg):
        attitude_samples.append(msg)
        writer.writerow([time.monotonic() - start, "attitude", *([""] * 14),
                         msg.yaw, msg.pitch, msg.roll, *msg.gyro])

    node.create_subscription(DjiMotorStateArray, "/sentry/motors", motors, qos_profile_sensor_data)
    node.create_subscription(ImuSample, "/sentry/imu", imu, qos_profile_sensor_data)
    node.create_subscription(Attitude, "/sentry/attitude", attitude, qos_profile_sensor_data)
    print(f"Recording passive feedback to {out}; no motor commands are published", flush=True)
    while time.monotonic() - start < args.seconds:
        if args.stop_file and Path(args.stop_file).exists():
            break
        rclpy.spin_once(node, timeout_sec=0.01)

summary = {"duration_s": time.monotonic() - start, "motors": [], "imu_samples": len(imu_samples),
           "attitude_samples": len(attitude_samples)}
for (bus, motor_id), samples in sorted(motor_samples.items()):
    summary["motors"].append({"can_bus": bus, "motor_id": motor_id, "samples": len(samples),
        "angle_median_rad": statistics.median(m.angle for m in samples),
        "ecd_min": min(m.raw_ecd for m in samples), "ecd_max": max(m.raw_ecd for m in samples),
        "max_abs_velocity_rad_s": max(abs(m.velocity) for m in samples)})
if imu_samples:
    gravity = [statistics.mean(int(m.accel_raw[i]) for m in imu_samples) for i in range(3)]
    summary["accel_mean_raw"] = gravity
    summary["accel_norm_g"] = math.sqrt(sum(v*v for v in gravity)) / 5461.333333
    summary["board_normal_tilt_deg"] = math.degrees(math.atan2(math.hypot(*gravity[:2]), abs(gravity[2])))
    summary["gyro_mean_raw"] = [statistics.mean(int(m.gyro_raw[i]) for m in imu_samples) for i in range(3)]
out.with_suffix(".json").write_text(json.dumps(summary, indent=2) + "\n")
print(json.dumps(summary, indent=2))
node.destroy_node()
rclpy.shutdown()
