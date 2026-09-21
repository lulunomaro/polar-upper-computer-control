#!/usr/bin/env python3
"""Automated pitch-only gravity-hold bench test.

Yaw output is zero. Pitch target is the current encoder position, so the
controller is only asked to hold, not to make a large move.
"""
import argparse
import csv
import math
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sentry_msgs.msg import Attitude, DjiMotorStateArray, GimbalState, RemoteControl

CTRL = '/gimbal_controller'


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def set_param(name, value):
    text = str(value).lower() if isinstance(value, bool) else str(value)
    result = subprocess.run(
        ['ros2', 'param', 'set', CTRL, name, text],
        capture_output=True, text=True, timeout=5.0)
    if result.returncode != 0:
        raise RuntimeError(f'param set {name}={value} failed: {result.stderr.strip()}')
    print(f'[param] {name}={value}', flush=True)


class PitchHoldTest(Node):
    def __init__(self):
        super().__init__('pitch_hold_test')
        self.rc = None
        self.state = None
        self.attitude = None
        self.motors = {}
        self.create_subscription(RemoteControl, '/sentry/remote_control',
                                 lambda m: setattr(self, 'rc', m), qos_profile_sensor_data)
        self.create_subscription(GimbalState, '/sentry/gimbal/state',
                                 lambda m: setattr(self, 'state', m), qos_profile_sensor_data)
        self.create_subscription(Attitude, '/sentry/attitude',
                                 lambda m: setattr(self, 'attitude', m), qos_profile_sensor_data)
        self.create_subscription(DjiMotorStateArray, '/sentry/motors',
                                 self.on_motors, qos_profile_sensor_data)

    def on_motors(self, msg):
        for m in msg.motors:
            if m.can_bus == 2 and m.motor_type == 2 and m.motor_id in (1, 2):
                self.motors[m.motor_id] = m

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.005)

    def wait_for(self, predicate, timeout, label):
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
            if predicate():
                return True
        raise RuntimeError(f'timeout waiting for {label}')

    def row(self):
        if self.attitude is None or 1 not in self.motors or 2 not in self.motors:
            return None
        y, p = self.motors[1], self.motors[2]
        a = self.attitude
        return [time.monotonic(), a.yaw, a.pitch, a.yaw_vel, a.pitch_vel,
                y.angle, p.angle, y.raw_current, p.raw_current,
                self.state.mode if self.state else -1,
                self.state.output_active if self.state else False]


def main():
    ap = argparse.ArgumentParser(description='Automated pitch-only gravity-hold test')
    ap.add_argument('--duration', type=float, default=5.0)
    ap.add_argument('--max-torque', type=float, default=0.5)
    ap.add_argument('--out', default='/tmp/pitch_hold_test.csv')
    ap.add_argument('--confirm-bench', action='store_true')
    ap.add_argument('--no-rc', action='store_true')
    args = ap.parse_args()
    if not args.confirm_bench:
        raise SystemExit('refusing to move motors without --confirm-bench')
    if not (0.0 < args.max_torque <= 0.5):
        raise SystemExit('max torque must be in (0, 0.5] N*m')

    rclpy.init()
    node = PitchHoldTest()
    enabled = False
    try:
        node.wait_for(lambda: node.rc is not None, 5.0, 'remote control')
        node.wait_for(lambda: node.attitude is not None, 5.0, 'attitude')
        node.wait_for(lambda: 1 in node.motors and 2 in node.motors, 5.0, 'gimbal motors')
        if args.no_rc:
            print('>>> bench_no_rc=true：跳过遥控器检查（仅台架）。', flush=True)
            set_param('bench_no_rc', True)
        else:
            print('>>> 请保持 SC 在中档（s0=3）。脚本会等待 30 秒。', flush=True)
            node.wait_for(lambda: node.rc.s[0] == 3, 30.0, 'SC middle (s0=3)')
            set_param('bench_no_rc', False)
        yaw_mid = node.motors[1].angle
        pitch_mid = node.motors[2].angle
        print(f'SC down confirmed. yaw_mid={yaw_mid:+.4f} pitch_mid={pitch_mid:+.4f}', flush=True)

        set_param('yaw_output_sign', 0.0)
        set_param('pitch_output_sign', 1.0)
        set_param('yaw_mid', yaw_mid)
        set_param('pitch_mid', pitch_mid)
        set_param('max_gimbal_torque', args.max_torque)
        set_param('yaw_velocity_max_out', args.max_torque)
        set_param('pitch_velocity_max_out', args.max_torque)
        set_param('yaw_velocity_max_iout', 0.0)
        set_param('pitch_velocity_max_iout', 0.02)
        set_param('yaw_angle_max_out', 13.0)
        set_param('pitch_angle_max_out', 15.0)
        set_param('init_timeout_sec', 3.0)
        set_param('require_arm_cycle', False)
        print('>>> 3 秒后允许输出。请确认 pitch 下坠路径安全。', flush=True)
        node.spin(3.0)
        set_param('enable_output', True)
        enabled = True
        print('>>> SC 中档已确认，等待 output_active=true。', flush=True)
        node.wait_for(lambda: node.state is not None and node.state.output_active, 30.0,
                      'pitch output active')
        print('>>> output_active=true，开始记录 pitch 保持。', flush=True)

        rows = []
        end = time.monotonic() + args.duration
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.005)
            row = node.row()
            if row is not None:
                rows.append(row)

        with open(args.out, 'w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(['t_mono', 'imu_yaw', 'imu_pitch', 'imu_yaw_vel', 'imu_pitch_vel',
                        'motor_yaw', 'motor_pitch', 'motor_yaw_current', 'motor_pitch_current',
                        'mode', 'active'])
            w.writerows(rows)

        if not rows:
            raise RuntimeError('no samples collected while output was active')
        motor_start = rows[0][6]
        motor_end = rows[-1][6]
        imu_start = rows[0][2]
        imu_end = rows[-1][2]
        vels = [r[4] for r in rows]
        max_speed = max(abs(v) for v in vels)
        signs = [1 if v > 0.02 else (-1 if v < -0.02 else 0) for v in vels]
        transitions = sum(1 for a, b in zip(signs, signs[1:]) if a and b and a != b)
        max_current = max(abs(r[8]) for r in rows)
        motor_drift = motor_end - motor_start
        imu_drift = imu_end - imu_start
        print(f'[result] motor_pitch start={motor_start:+.4f} end={motor_end:+.4f} drift={motor_drift:+.4f} rad', flush=True)
        print(f'[result] imu_pitch start={imu_start:+.4f} end={imu_end:+.4f} drift={imu_drift:+.4f} rad', flush=True)
        print(f'[result] max_speed={max_speed:.4f} rad/s sign_changes={transitions} '
              f'max_current={max_current:.0f}', flush=True)
        stable = transitions <= 5 and max_speed <= 0.5
        held = abs(imu_drift) <= 0.05
        print(f'[verdict] held={held} stable={stable}', flush=True)
        print(f'[csv] {args.out}', flush=True)
    finally:
        if enabled:
            try:
                set_param('enable_output', False)
            except Exception as e:
                print(f'[warn] disable output failed: {e}', flush=True)
        try:
            set_param('bench_no_rc', False)
        except Exception:
            pass
        try:
            set_param('require_arm_cycle', True)
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()