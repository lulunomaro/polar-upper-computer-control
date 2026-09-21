#!/usr/bin/env python3
"""Short, bounded open-loop torque polarity test for the gimbal.

The gimbal controller MUST NOT be running. This script sends one motor a small
torque pulse, then commands NaN/zero, and records the resulting IMU and motor
feedback.
"""
import argparse
import math
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sentry_msgs.msg import (
    Attitude,
    DjiMotorState,
    DjiMotorStateArray,
    MotorCommandArray,
    MotorCommand,
)


class OpenLoopProbe(Node):
    def __init__(self):
        super().__init__('gimbal_open_loop_probe')
        self.attitude = None
        self.target_motor = None
        self.target_id = 1
        self.create_subscription(
            Attitude, '/sentry/attitude', self.on_attitude, qos_profile_sensor_data)
        self.create_subscription(
            DjiMotorStateArray, '/sentry/motors', self.on_motors, qos_profile_sensor_data)
        self.pub = self.create_publisher(
            MotorCommandArray, '/sentry/gimbal/motor_commands', QoSProfile(depth=10))

    def on_attitude(self, msg):
        self.attitude = msg

    def on_motors(self, msg):
        for motor in msg.motors:
            if (motor.can_bus == 2 and motor.motor_type == DjiMotorState.TYPE_M6020
                    and motor.motor_id == self.target_id):
                self.target_motor = motor

    def row(self):
        if self.attitude is None:
            return None
        a = self.attitude
        m = self.target_motor
        if m is None:
            return (a.yaw, a.pitch, a.yaw_vel, a.pitch_vel,
                    float('nan'), float('nan'), float('nan'), float('nan'))
        return (a.yaw, a.pitch, a.yaw_vel, a.pitch_vel,
                m.angle, m.velocity, m.raw_current, m.raw_rpm)


def spin_for(node, seconds):
    deadline = time.monotonic() + seconds
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.002)


def sample(node, seconds):
    out = []
    deadline = time.monotonic() + seconds
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.002)
        row = node.row()
        if row is not None:
            out.append(row)
    return out


def mean(vals, idx):
    finite = [x[idx] for x in vals if math.isfinite(x[idx])]
    return statistics.fmean(finite) if finite else float('nan')


def publish_torque(node, motor_id, torque, seconds, rate=200.0):
    period = 1.0 / rate
    deadline = time.monotonic() + seconds
    while rclpy.ok() and time.monotonic() < deadline:
        msg = MotorCommandArray()
        msg.header.stamp = node.get_clock().now().to_msg()
        cmd = MotorCommand()
        cmd.can_bus = 2
        cmd.motor_type = DjiMotorState.TYPE_M6020
        cmd.motor_id = motor_id
        cmd.control_torque = torque
        msg.commands.append(cmd)
        node.pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=period)


def show(label, vals):
    print(
        f'{label:8s} imu_yaw={mean(vals,0):+.4f} imu_pitch={mean(vals,1):+.4f} '
        f'imu_yaw_vel={mean(vals,2):+.4f} motor_angle={mean(vals,4):+.4f} '
        f'motor_vel={mean(vals,5):+.4f} raw_current={mean(vals,6):+.1f} '
        f'raw_rpm={mean(vals,7):+.1f}', flush=True)


def main():
    ap = argparse.ArgumentParser(description='Bounded open-loop gimbal polarity probe')
    ap.add_argument('--axis', choices=['yaw', 'pitch'], required=True)
    ap.add_argument('--torque', type=float, required=True)
    ap.add_argument('--duration', type=float, default=0.20)
    ap.add_argument('--confirm', action='store_true')
    ap.add_argument('--yes', action='store_true')
    args = ap.parse_args()
    if not args.confirm:
        raise SystemExit('refusing to move motors without --confirm; keep the robot supported')
    # yaw has no gravity load; pitch remains more conservative because it can fall.
    limit = 0.50 if args.axis == 'yaw' else 2.223
    if not math.isfinite(args.torque) or abs(args.torque) > limit:
        raise SystemExit(f'torque must be finite and |torque| <= {limit:.2f} N*m for {args.axis}')
    if not args.yes:
        raise SystemExit('also pass --yes after physically supporting the gimbal')

    rclpy.init()
    node = OpenLoopProbe()
    node.target_id = 1 if args.axis == 'yaw' else 2
    print('waiting for IMU...', flush=True)
    spin_for(node, 2.0)
    if node.attitude is None:
        raise SystemExit('no /sentry/attitude data')
    base = sample(node, 0.30)
    print(f'axis={args.axis} motor_id={node.target_id} torque={args.torque:+.4f} N*m duration={args.duration:.3f}s', flush=True)
    show('baseline', base)

    publish_torque(node, node.target_id, args.torque, args.duration)
    during = sample(node, args.duration)
    publish_torque(node, node.target_id, math.nan, 0.30)
    after = sample(node, 1.0)
    show('during', during)
    show('after', after)
    print(f'delta_imu_yaw={mean(during,0)-mean(base,0):+.4f} delta_imu_pitch={mean(during,1)-mean(base,1):+.4f}', flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()