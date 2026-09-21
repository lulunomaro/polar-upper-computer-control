#!/usr/bin/env python3
"""Automated pitch small-step response test using LoopSignal injection.

Yaw output is zero. Pitch receives a bounded reference step and then returns
to zero. The script records the full response and prints step metrics.
"""
import argparse
import csv
import math
import statistics
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sentry_msgs.msg import Attitude, DjiMotorStateArray, GimbalState, LoopSignal, RemoteControl

CTRL = '/gimbal_controller'
LOOP = 'gimbal_pitch_angle'


def set_param(name, value, tries=6):
    # 容器刚起来时 ros2 param set 可能撞上 gimbal_controller 还没就绪（Node not found），
    # 这里做几次重试，避免测试因为启动竞态直接失败。
    text = str(value).lower() if isinstance(value, bool) else str(value)
    last = ''
    for _ in range(tries):
        r = subprocess.run(['ros2', 'param', 'set', CTRL, name, text],
                           capture_output=True, text=True, timeout=5.0)
        if r.returncode == 0:
            print(f'[param] {name}={value}', flush=True)
            return
        last = (r.stderr or r.stdout).strip()
        time.sleep(0.5)
    raise RuntimeError(f'param set {name}={value} failed: {last}')


class PitchStep(Node):
    def __init__(self):
        super().__init__('pitch_step_test')
        self.rc = self.state = self.attitude = None
        self.motors = {}
        self.create_subscription(RemoteControl, '/sentry/remote_control',
                                 lambda m: setattr(self, 'rc', m), qos_profile_sensor_data)
        self.create_subscription(GimbalState, '/sentry/gimbal/state',
                                 lambda m: setattr(self, 'state', m), qos_profile_sensor_data)
        self.create_subscription(Attitude, '/sentry/attitude',
                                 lambda m: setattr(self, 'attitude', m), qos_profile_sensor_data)
        self.create_subscription(DjiMotorStateArray, '/sentry/motors',
                                 self.on_motors, qos_profile_sensor_data)
        self.sig = self.create_publisher(LoopSignal, '/sentry/test/loop_signal', QoSProfile(depth=10))

    def on_motors(self, msg):
        for m in msg.motors:
            if m.can_bus == 2 and m.motor_type == 2 and m.motor_id in (1, 2):
                self.motors[m.motor_id] = m

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.005)

    def wait_for(self, pred, timeout, label):
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
            if pred():
                return
        raise RuntimeError(f'timeout waiting for {label}')

    def current_row(self):
        # 第 1 列必须是控制环坐标的 pitch：state.pitch = attitude.pitch - 启动时锁定的零位，
        # 而 LoopSignal 覆盖的 ref_pitch_ 也在同一坐标。
        # 早先这里记的是原始 attitude.pitch，基准与注入值差了一个启动零位
        # （2026-09-21 台架实测差 0.635 rad）：想发向上 0.05，实际发成了
        # 向下 0.58，云台直接顶死在最大俯角止点上。
        if self.attitude is None or self.state is None or 1 not in self.motors or 2 not in self.motors:
            return None
        a = self.attitude
        p = self.motors[2]
        return [time.monotonic(), self.state.pitch, a.pitch_vel, p.angle, p.raw_current,
                self.state.output_active, a.pitch]

    def run_signal(self, value, seconds, rate=50.0, guard_center=None, guard_tol=None):
        # 双重保护（坐标系/符号写错时不会把云台顶到机械止点）：
        #   1) 注入的 ref 限幅在 center 加减 guard_tol；
        #   2) 实测控制坐标 pitch 一旦偏离 center 超过 guard_tol 立刻停输出。
        rows = []
        send = float(value)
        if guard_center is not None and guard_tol is not None:
            clamped = max(min(send, guard_center + guard_tol), guard_center - guard_tol)
            if abs(clamped - send) > 1e-9:
                print(f'[warn] 注入值被限幅: {send:+.4f} -> {clamped:+.4f}', flush=True)
            send = clamped
        end = time.monotonic() + seconds
        period = 1.0 / rate
        next_pub = time.monotonic()
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.002)
            now = time.monotonic()
            if now >= next_pub:
                m = LoopSignal()
                m.header.stamp = self.get_clock().now().to_msg()
                m.loop = LOOP
                m.signal = float(send)
                m.enable = True
                self.sig.publish(m)
                next_pub = now + period
            row = self.current_row()
            if row is not None:
                rows.append(row)
                if guard_center is not None and guard_tol is not None:
                    if abs(row[1] - guard_center) > guard_tol:
                        print(f'[abort] 保护触发: ctrl_pitch={row[1]:+.4f} 偏离中心 '
                              f'{guard_center:+.4f} 超过 {guard_tol:.3f} rad，立即停输出', flush=True)
                        self.stop_signal()
                        break
        return rows

    def stop_signal(self):
        m = LoopSignal()
        m.header.stamp = self.get_clock().now().to_msg()
        m.loop = LOOP
        m.signal = 0.0
        m.enable = False
        self.sig.publish(m)


def mean_last(rows, idx, n=100):
    vals = [r[idx] for r in rows[-n:]]
    return statistics.fmean(vals) if vals else float('nan')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--step', type=float, default=0.1)
    ap.add_argument('--torque', type=float, default=0.5)
    ap.add_argument('--out', default='/tmp/pitch_step_test.csv')
    ap.add_argument('--confirm-bench', action='store_true')
    ap.add_argument('--no-rc', action='store_true')
    ap.add_argument('--pitch-kp', type=float, default=0.237120)
    args = ap.parse_args()
    if not args.confirm_bench:
        raise SystemExit('refusing to move motors without --confirm-bench')
    if not (0.0 < args.torque <= 2.223):
        raise SystemExit('torque must be in (0, 2.223] N*m')
    if not (0.02 <= abs(args.step) <= 0.2):
        raise SystemExit('|step| must be in [0.02, 0.2] rad')

    rclpy.init()
    node = PitchStep()
    enabled = False
    try:
        node.wait_for(lambda: node.rc is not None, 5.0, 'remote control')
        node.wait_for(lambda: node.attitude is not None, 5.0, 'attitude')
        node.wait_for(lambda: 1 in node.motors and 2 in node.motors, 5.0, 'gimbal motors')
        # bridge / imu 会先起来，云台节点晚 1~2 秒；不等它就会出现 Node not found
        node.wait_for(lambda: node.state is not None, 15.0, 'gimbal controller state')
        if args.no_rc:
            print('>>> bench_no_rc=true：跳过遥控器检查（仅台架）。', flush=True)
            set_param('bench_no_rc', True)
        else:
            print('>>> 请保持 SC 在中档（s0=3）。', flush=True)
            node.wait_for(lambda: node.rc.s[0] == 3, 30.0, 'SC middle (s0=3)')
            set_param('bench_no_rc', False)
        pitch_mid = node.motors[2].angle
        yaw_mid = node.motors[1].angle

        set_param('yaw_output_sign', 0.0)
        set_param('pitch_output_sign', 1.0)
        set_param('yaw_mid', yaw_mid)
        set_param('pitch_mid', pitch_mid)
        set_param('max_gimbal_torque', args.torque)
        set_param('yaw_velocity_max_out', args.torque)
        set_param('pitch_velocity_max_out', args.torque)
        set_param('pitch_velocity_kp', args.pitch_kp)
        set_param('yaw_velocity_max_iout', 0.0)
        set_param('pitch_velocity_max_iout', 0.02)
        set_param('yaw_angle_max_out', 13.0)
        set_param('pitch_angle_max_out', 15.0)
        set_param('init_timeout_sec', 3.0)
        set_param('require_arm_cycle', False)
        print('>>> 3 秒后允许 pitch 输出。', flush=True)
        node.spin(3.0)
        set_param('enable_output', True)
        enabled = True
        node.wait_for(lambda: node.state is not None and node.state.output_active, 30.0,
                      'pitch output active')
        node.wait_for(lambda: node.state is not None and node.state.initialized, 10.0,
                      'pitch initialized')
        node.spin(0.5)
        initial_ref = float(node.state.pitch)
        print(f'>>> 当前 pitch={initial_ref:+.4f} rad；先保持 1 秒测真实基线。', flush=True)
        baseline = node.run_signal(initial_ref, 1.0)
        baseline_actual = statistics.fmean(r[1] for r in baseline) if baseline else initial_ref
        print(f'>>> 实际保持基线={baseline_actual:+.4f} rad；开始 +{args.step:.3f} rad 阶跃。', flush=True)
        guard_tol = abs(args.step) * 1.5 + 0.05
        print(f'>>> 保护阈值 guard_tol={guard_tol:.3f} rad（超出立即停输出）', flush=True)
        step_rows = node.run_signal(baseline_actual + args.step, 3.0,
                                    guard_center=baseline_actual, guard_tol=guard_tol)
        return_rows = node.run_signal(baseline_actual, 3.0,
                                      guard_center=baseline_actual, guard_tol=guard_tol)
        node.stop_signal()
        node.spin(0.3)

        all_rows = baseline + step_rows + return_rows
        with open(args.out, 'w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(['t_mono', 'ctrl_pitch', 'imu_pitch_vel', 'motor_pitch',
                        'motor_pitch_current', 'active', 'imu_pitch_raw'])
            w.writerows(all_rows)

        base = mean_last(baseline, 1)
        step_final = mean_last(step_rows, 1)
        return_final = mean_last(return_rows, 1)
        if args.step > 0:
            extreme = max(r[1] for r in step_rows)
            overshoot = extreme - base - args.step
        else:
            extreme = min(r[1] for r in step_rows)
            overshoot = base + args.step - extreme
        reached = step_final - base
        vels = [r[2] for r in all_rows]
        max_speed = max(abs(v) for v in vels)
        signs = [1 if v > 0.02 else (-1 if v < -0.02 else 0) for v in vels]
        transitions = sum(1 for a, b in zip(signs, signs[1:]) if a and b and a != b)
        max_current = max(abs(r[4]) for r in all_rows)
        print(f'[result] base={base:+.4f} step_final={step_final:+.4f} return_final={return_final:+.4f}', flush=True)
        print(f'[result] reached={reached:+.4f} overshoot={overshoot:+.4f} rad', flush=True)
        print(f'[result] max_speed={max_speed:.4f} sign_changes={transitions} max_current={max_current:.0f}', flush=True)
        reached_ok = reached * (1.0 if args.step > 0 else -1.0) >= 0.6 * abs(args.step)
        overshoot_ok = overshoot <= 0.5 * abs(args.step)
        return_ok = abs(return_final - base) <= 0.05
        stable = transitions <= 8 and max_speed <= 1.0
        print(f'[verdict] reached_ok={reached_ok} overshoot_ok={overshoot_ok} return_ok={return_ok} stable={stable}', flush=True)
        print(f'[csv] {args.out}', flush=True)
    finally:
        try:
            node.stop_signal()
        except Exception:
            pass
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