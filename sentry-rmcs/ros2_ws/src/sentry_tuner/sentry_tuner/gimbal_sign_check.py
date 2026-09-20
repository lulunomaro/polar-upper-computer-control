#!/usr/bin/env python3
"""Zero-output gimbal motor/IMU sign-check recorder.

This tool never publishes motor commands. It records GM6020 encoder/rpm and
BMI088 Euler/gyro data to CSV so signs and axes can be verified by hand.
"""
import argparse
import csv
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sentry_msgs.msg import Attitude, DjiMotorStateArray


class SignCheck(Node):
    def __init__(self):
        super().__init__('gimbal_sign_check')
        self.attitude = None
        self.motors = {}
        self.create_subscription(
            Attitude, '/sentry/attitude', self.on_attitude, qos_profile_sensor_data)
        self.create_subscription(
            DjiMotorStateArray, '/sentry/motors', self.on_motors, qos_profile_sensor_data)

    def on_attitude(self, msg):
        self.attitude = msg

    def on_motors(self, msg):
        for motor in msg.motors:
            if motor.can_bus == 2 and motor.motor_type == 2 and motor.motor_id in (1, 2):
                self.motors[motor.motor_id] = motor

    def row(self):
        if self.attitude is None or 1 not in self.motors or 2 not in self.motors:
            return None
        yaw = self.motors[1]
        pitch = self.motors[2]
        if not (yaw.online and pitch.online):
            return None
        return [
            time.monotonic(),
            self.attitude.yaw,
            self.attitude.pitch,
            self.attitude.yaw_vel,
            self.attitude.pitch_vel,
            yaw.angle,
            pitch.angle,
            yaw.velocity,
            pitch.velocity,
            yaw.raw_ecd,
            pitch.raw_ecd,
            yaw.raw_rpm,
            pitch.raw_rpm,
        ]


def main():
    parser = argparse.ArgumentParser(description='Zero-output gimbal sign check recorder')
    parser.add_argument('--duration', type=float, default=45.0)
    parser.add_argument('--rate', type=float, default=100.0)
    parser.add_argument('--out', default='/tmp/gimbal_sign_check.csv')
    args = parser.parse_args()

    rclpy.init()
    node = SignCheck()
    fieldnames = [
        't_mono',
        'imu_yaw', 'imu_pitch', 'imu_yaw_vel', 'imu_pitch_vel',
        'motor_yaw', 'motor_pitch', 'motor_yaw_vel', 'motor_pitch_vel',
        'motor_yaw_ecd', 'motor_pitch_ecd', 'motor_yaw_rpm', 'motor_pitch_rpm',
    ]
    samples = 0
    period = 1.0 / max(args.rate, 1.0)
    deadline = time.monotonic() + max(args.duration, 1.0)
    next_sample = time.monotonic()
    with open(args.out, 'w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(fieldnames)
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
    node.destroy_node()
    rclpy.shutdown()
    print(f'wrote {samples} samples to {args.out}')


if __name__ == '__main__':
    main()