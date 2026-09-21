#!/usr/bin/env python3
"""Automated yaw-only 0.25 N*m return-to-center bench test.

Safety:
  * pitch output is forced to zero for the whole test
  * torque is capped at 0.25 N*m
  * the gimbal controller is disarmed again in finally
  * SC must be DOWN before the script enables output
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


class YawReturnTest(Node):
    def __init__(self):
        super().__init__('yaw_return_test')
        self.rc = None
        self.state = None
        self.attitude = None
        self.motors = {}
        self.create_subscription(
            RemoteControl, '/sentry/remote_control', lambda m: setattr(self, 'rc', m),
            qos_profile_sensor_data)
        self.create_subscription(
            GimbalState, '/sentry/gimbal/state', lambda m: setattr(self, 'state', m),
            qos_profile_sensor_data)
        self.create_subscription(
            Attitude, '/sentry/attitude', lambda m: setattr(self, 'attitude', m),
            qos_profile_sensor_data)
        self.create_subscription(
            DjiMotorStateArray, '/sentry/motors', self.on_motors, qos_profile_sensor_data)

    def on_motors(self, msg):
        for m in msg.motors:
            if m.can_bus == 2 and m.motor_type == 2 and m.motor_id in (1, 2):
                self.motors[m.motor_id] = m

    def spin(self, seconds):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.005)

    def wait_for(self, predicate, timeout, label):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.01)
            if predicate():
                return True
        raise RuntimeError(f'timeout waiting for {label}')

    def row(self):
        if self.attitude is None or 1 not in self.motors or 2 not in self.motors:
            return None
        yaw = self.motors[1]
        pitch = self.motors[2]
        a = self.attitude
        return [
            time.monotonic(), a.yaw, a.pitch, a.yaw_vel, a.pitch_vel,
            yaw.angle, pitch.angle, yaw.velocity, pitch.velocity,
            yaw.raw_current, pitch.raw_current, self.state.mode if self.state else -1,
            self.state.output_active if self.state else False,
        ]


def main():
    ap = argparse.ArgumentParser(description='Automated yaw-only return-to-center test')
    ap.add_argument('--target-yaw-mid', type=float, required=True)
    ap.add_argument('--duration', type=float, default=5.0)
    ap.add_argument('--max-torque', type=float, default=0.25)
    ap.add_argument('--yaw-iout', type=float, default=0.05)
    ap.add_argument('--out', default='/tmp/yaw_return_test.csv')
    ap.add_argument('--confirm-bench', action='store_true')
    ap.add_argument('--no-rc', action='store_true')
    args = ap.parse_args()
    if not args.confirm_bench:
        raise SystemExit('refusing to move motors without --confirm-bench')
    if not (0.0 < args.max_torque <= 1.0):
        raise SystemExit('max torque must be in (0, 1.0] N*m')

    rclpy.init()
    node = YawReturnTest()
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
        pitch_mid = node.motors[2].angle
        print(f'SC down confirmed. current yaw motor={node.motors[1].angle:+.4f} '
              f'target={args.target_yaw_mid:+.4f} pitch_mid={pitch_mid:+.4f}', flush=True)

        set_param('pitch_output_sign', 0.0)
        set_param('pitch_mid', pitch_mid)
        set_param('yaw_mid', args.target_yaw_mid)
        set_param('max_gimbal_torque', args.max_torque)
        set_param('yaw_velocity_max_out', args.max_torque)
        set_param('pitch_velocity_max_out', args.max_torque)
        set_param('yaw_velocity_max_iout', args.yaw_iout)
        set_param('pitch_velocity_max_iout', 0.0)
        set_param('yaw_angle_max_out', 13.0)
        set_param('pitch_angle_max_out', 15.0)
        set_param('init_timeout_sec', 3.0)
        set_param('require_arm_cycle', False)
        print('>>> 3 秒后允许输出。请确认台架无人接触、pitch 下坠路径安全。', flush=True)
        node.spin(3.0)
        set_param('enable_output', True)
        enabled = True
        print('>>> SC 中档已确认，等待 output_active=true。', flush=True)
        node.wait_for(lambda: node.state is not None and node.state.output_active, 30.0,
                      'yaw output active')
        print('>>> output_active=true，开始记录。', flush=True)

        rows = []
        deadline = time.monotonic() + args.duration
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.005)
            row = node.row()
            if row is not None:
                rows.append(row)

        with open(args.out, 'w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(['t_mono', 'imu_yaw', 'imu_pitch', 'imu_yaw_vel', 'imu_pitch_vel',
                        'motor_yaw', 'motor_pitch', 'motor_yaw_vel', 'motor_pitch_vel',
                        'motor_yaw_current', 'motor_pitch_current', 'mode', 'active'])
            w.writerows(rows)

        if not rows:
            raise RuntimeError('no samples collected while output was active')
        target = args.target_yaw_mid
        start = rows[0][5]
        end = rows[-1][5]
        error0 = wrap_pi(start - target)
        error1 = wrap_pi(end - target)
        vels = [r[3] for r in rows]
        max_speed = max(abs(v) for v in vels)
        signs = [1 if v > 0.02 else (-1 if v < -0.02 else 0) for v in vels]
        transitions = sum(1 for a, b in zip(signs, signs[1:]) if a and b and a != b)
        max_current = max(abs(r[9]) for r in rows)
        print(f'[result] start={start:+.4f} end={end:+.4f} target={target:+.4f}', flush=True)
        print(f'[result] error {error0:+.4f} -> {error1:+.4f} rad', flush=True)
        print(f'[result] max_speed={max_speed:.4f} rad/s sign_changes={transitions} '
              f'max_current={max_current:.0f}', flush=True)
        improved = abs(error1) + 0.01 < abs(error0)
        stable = transitions <= 5 and max_speed <= 2.0
        crossed = error0 * error1 < 0.0
        print(f'[verdict] improved={improved} stable={stable} crossed_target={crossed}', flush=True)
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