#!/usr/bin/env python3
"""Short, bounded open-loop torque polarity test for the gimbal.

The gimbal controller MUST NOT be running. This script sends one motor a small
torque pulse, then commands NaN/zero, and records the resulting IMU change.
"""
import argparse
import math
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sentry_msgs.msg import Attitude, DjiMotorState, MotorCommandArray, MotorCommand


class OpenLoopProbe(Node):
    def __init__(self):
        super().__init__('gimbal_open_loop_probe')
        self.attitude = None
        self.create_subscription(
            Attitude, '/sentry/attitude', self.on_attitude, qos_profile_sensor_data)
        self.pub = self.create_publisher(
            MotorCommandArray, '/sentry/gimbal/motor_commands', QoSProfile(depth=10))

    def on_attitude(self, msg):
        self.attitude = msg


def spin_for(node, seconds):
    deadline = time.monotonic() + seconds
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.002)


def sample(node, seconds):
    out = []
    deadline = time.monotonic() + seconds
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.002)
        if node.attitude is not None:
            a = node.attitude
            out.append((a.yaw, a.pitch, a.yaw_vel, a.pitch_vel))
    return out


def mean(vals, idx):
    return statistics.fmean(x[idx] for x in vals) if vals else float('nan')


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


def main():
    ap = argparse.ArgumentParser(description='Bounded open-loop gimbal polarity probe')
    ap.add_argument('--axis', choices=['yaw', 'pitch'], required=True)
    ap.add_argument('--torque', type=float, required=True, help='N*m; keep <= 0.05')
    ap.add_argument('--duration', type=float, default=0.20)
    ap.add_argument('--confirm', action='store_true')
    ap.add_argument('--yes', action='store_true')
    args = ap.parse_args()
    if not args.confirm:
        raise SystemExit('refusing to move motors without --confirm; keep the robot supported')
    # yaw has no gravity load; pitch remains more conservative because it can fall.
    limit = 0.20 if args.axis == 'yaw' else 0.10
    if not math.isfinite(args.torque) or abs(args.torque) > limit:
        raise SystemExit(f'torque must be finite and |torque| <= {limit:.2f} N*m for {args.axis}')
    if not args.yes:
        raise SystemExit('also pass --yes after physically supporting the gimbal')

    rclpy.init()
    node = OpenLoopProbe()
    motor_id = 1 if args.axis == 'yaw' else 2
    print('waiting for IMU...', flush=True)
    spin_for(node, 2.0)
    if node.attitude is None:
        raise SystemExit('no /sentry/attitude data')
    base = sample(node, 0.30)
    print(f'axis={args.axis} motor_id={motor_id} torque={args.torque:+.4f} N*m duration={args.duration:.3f}s', flush=True)
    print(f'baseline yaw={mean(base,0):+.4f} pitch={mean(base,1):+.4f} yaw_vel={mean(base,2):+.4f} pitch_vel={mean(base,3):+.4f}', flush=True)

    publish_torque(node, motor_id, args.torque, args.duration)
    during = sample(node, args.duration)
    publish_torque(node, motor_id, math.nan, 0.30)
    after = sample(node, 1.0)
    print(f'during   yaw={mean(during,0):+.4f} pitch={mean(during,1):+.4f} yaw_vel={mean(during,2):+.4f} pitch_vel={mean(during,3):+.4f}', flush=True)
    print(f'after    yaw={mean(after,0):+.4f} pitch={mean(after,1):+.4f} yaw_vel={mean(after,2):+.4f} pitch_vel={mean(after,3):+.4f}', flush=True)
    print(f'delta_yaw={mean(during,0)-mean(base,0):+.4f} delta_pitch={mean(during,1)-mean(base,1):+.4f}', flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()