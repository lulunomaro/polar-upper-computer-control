#!/usr/bin/env python3
"""Zero-output gimbal motor/IMU sign-check recorder.

This tool never publishes motor commands.  All IMU columns are the raw
``/sentry/attitude`` coordinate; motor columns are GM6020 encoder
coordinates.  They are intentionally named differently so they cannot be
mistaken for the controller's latched control coordinates.
"""
import argparse
import csv
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sentry_msgs.msg import Attitude, DjiMotorStateArray

try:
    from sentry_tuner.bench_common import is_finite, require_finite
except ImportError:
    from bench_common import is_finite, require_finite  # type: ignore


class SignCheck(Node):
    def __init__(self):
        super().__init__("gimbal_sign_check")
        self.attitude = None
        self.motors = {}
        self.create_subscription(Attitude, "/sentry/attitude",
                                 self.on_attitude, qos_profile_sensor_data)
        self.create_subscription(DjiMotorStateArray, "/sentry/motors",
                                 self.on_motors, qos_profile_sensor_data)

    def on_attitude(self, msg):
        self.attitude = msg

    def on_motors(self, msg):
        for motor in msg.motors:
            if (motor.can_bus == 2 and motor.motor_type == 2 and
                    motor.motor_id in (1, 2) and motor.online):
                self.motors[motor.motor_id] = motor

    def row(self):
        if self.attitude is None or 1 not in self.motors or 2 not in self.motors:
            return None
        yaw = self.motors[1]
        pitch = self.motors[2]
        a = self.attitude
        values = (a.yaw, a.pitch, a.yaw_vel, a.pitch_vel,
                  yaw.angle, pitch.angle, yaw.velocity, pitch.velocity,
                  yaw.raw_ecd, pitch.raw_ecd, yaw.raw_rpm, pitch.raw_rpm)
        if not all(is_finite(v) for v in values):
            return None
        return [time.monotonic(), float(a.yaw), float(a.pitch),
                float(a.yaw_vel), float(a.pitch_vel),
                float(yaw.angle), float(pitch.angle),
                float(yaw.velocity), float(pitch.velocity),
                float(yaw.raw_ecd), float(pitch.raw_ecd),
                float(yaw.raw_rpm), float(pitch.raw_rpm)]


def main():
    parser = argparse.ArgumentParser(description="Zero-output gimbal sign check recorder")
    parser.add_argument("--duration", type=float, default=45.0)
    parser.add_argument("--rate", type=float, default=100.0)
    parser.add_argument("--out", default="/tmp/gimbal_sign_check.csv")
    args = parser.parse_args()
    require_finite("--duration", args.duration, lo=0.1, hi=3600.0)
    require_finite("--rate", args.rate, lo=1.0, hi=1000.0)

    rclpy.init()
    node = SignCheck()
    samples = 0
    try:
        period = 1.0 / args.rate
        deadline = time.monotonic() + args.duration
        next_sample = time.monotonic()
        with open(args.out, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                "t_mono", "imu_yaw_raw", "imu_pitch_raw",
                "imu_yaw_vel_raw", "imu_pitch_vel_raw",
                "motor_yaw_angle", "motor_pitch_angle",
                "motor_yaw_vel", "motor_pitch_vel",
                "motor_yaw_ecd", "motor_pitch_ecd",
                "motor_yaw_rpm", "motor_pitch_rpm",
            ])
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.005)
                now = time.monotonic()
                if now < next_sample:
                    continue
                row = node.row()
                if row is not None:
                    writer.writerow(row)
                    samples += 1
                    if samples % 100 == 0:
                        f.flush()
                next_sample = now + period
        print(f"wrote {samples} samples to {args.out}")
        return 0 if samples else 2
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
