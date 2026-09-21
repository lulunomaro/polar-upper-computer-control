#!/usr/bin/env python3
"""pitch 重力前馈辨识：慢速参考角斜坡 + 力矩/角度记录。

为什么不发阶跃：
    pitch 被炮管重力压在最大俯角止点上，力矩阶跃会在静摩擦/止点处
    出现 攒力-挣脱-砸回 的连续卡顿（2026-09-21 台架两次实测）。
    这里改成 0.02 rad/s 级慢斜坡（走节点的 ref 限速），让每个角度点近似静态，
    记录稳态力矩，拟合 tau_g(theta) = a*cos(theta) + b*sin(theta)，
    填回 gimbal_controller 的 pitch_gravity_ff_cos / pitch_gravity_ff_sin。

安全：
    * 力矩上限默认 1.0 N*m（GM6020 额定 1.2 / 堵转 2.223）
    * 力矩变化率默认 1.0 N*m/s（力矩从 0 平滑爬到上限要 1 秒）
    * 实测角速度超过 --abort-vel 立刻停输出
    * 在力矩上限附近卡住超过 --stall-sec 秒立刻停输出（说明抬不起来）
    * finally 里恢复 enable_output=false / bench_no_rc=false / require_arm_cycle=true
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
from sentry_msgs.msg import (Attitude, DjiMotorStateArray, GimbalState,
                             LoopSignal, RemoteControl)

CTRL = '/gimbal_controller'
LOOP = 'gimbal_pitch_angle'
TORQUE_PER_RAW = 7.41e-5          # GM6020 输出端 N*m / raw


def set_param(name, value, tries=6):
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


class PitchGravityId(Node):
    def __init__(self):
        super().__init__('pitch_gravity_id')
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

    def row(self):
        if self.state is None or self.attitude is None or 2 not in self.motors:
            return None
        p = self.motors[2]
        return [time.monotonic(), self.state.pitch, self.state.ref_pitch,
                self.attitude.pitch_vel, p.angle, p.raw_current,
                p.raw_current * TORQUE_PER_RAW, self.state.output_active]

    def hold(self, value, seconds, rate=50.0, guard=None):
        rows = []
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
                m.signal = float(value)
                m.enable = True
                self.sig.publish(m)
                next_pub = now + period
            r = self.row()
            if r is not None:
                rows.append(r)
                if guard is not None and guard(r):
                    print('[abort] 保护触发，立即停输出', flush=True)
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


def fit(pts):
    """最小二乘拟合 tau = a*cos(theta) + b*sin(theta)（不依赖 numpy）。"""
    scc = scs = sss = syc = sys_ = 0.0
    for th, tau in pts:
        c, s = math.cos(th), math.sin(th)
        scc += c * c
        scs += c * s
        sss += s * s
        syc += tau * c
        sys_ += tau * s
    det = scc * sss - scs * scs
    if abs(det) < 1e-9:
        return None
    a = (syc * sss - sys_ * scs) / det
    b = (scc * sys_ - scs * syc) / det
    return a, b


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--span', type=float, default=-0.40, help='负=向上（默认），正=向下')
    ap.add_argument('--ramp-rate', type=float, default=0.02, help='参考角斜坡 rad/s')
    ap.add_argument('--max-torque', type=float, default=1.0)
    ap.add_argument('--torque-slew', type=float, default=1.0, help='力矩变化率上限 N*m/s')
    ap.add_argument('--abort-vel', type=float, default=0.30)
    ap.add_argument('--stall-sec', type=float, default=4.0)
    ap.add_argument('--out', default='/tmp/pitch_gravity_id.csv')
    ap.add_argument('--confirm-bench', action='store_true')
    ap.add_argument('--no-rc', action='store_true')
    args = ap.parse_args()
    if not args.confirm_bench:
        raise SystemExit('refusing to move motors without --confirm-bench')
    if not (0.0 < args.max_torque <= 2.223):
        raise SystemExit('max torque must be in (0, 2.223] N*m')
    if not (0.005 <= abs(args.ramp_rate) <= 0.2):
        raise SystemExit('|ramp-rate| must be in [0.005, 0.2] rad/s')
    if not (0.02 <= abs(args.span) <= 0.6):
        raise SystemExit('|span| must be in [0.02, 0.6] rad')

    rclpy.init()
    node = PitchGravityId()
    enabled = False
    try:
        node.wait_for(lambda: node.rc is not None, 5.0, 'remote control')
        node.wait_for(lambda: node.attitude is not None, 5.0, 'attitude')
        node.wait_for(lambda: 1 in node.motors and 2 in node.motors, 5.0, 'gimbal motors')
        node.wait_for(lambda: node.state is not None, 15.0, 'gimbal controller state')
        if args.no_rc:
            print('>>> bench_no_rc=true（跳过遥控器检查，仅台架）', flush=True)
            set_param('bench_no_rc', True)
        else:
            print('>>> 请保持 SC 在中档（s0=3）。', flush=True)
            node.wait_for(lambda: node.rc.s[0] == 3, 30.0, 'SC middle (s0=3)')
            set_param('bench_no_rc', False)

        pitch_mid = node.motors[2].angle
        yaw_mid = node.motors[1].angle
        set_param('yaw_output_sign', 0.0)          # 辨识期间 yaw 不出力
        set_param('pitch_output_sign', 1.0)
        set_param('yaw_mid', yaw_mid)
        set_param('pitch_mid', pitch_mid)
        set_param('max_gimbal_torque', args.max_torque)
        set_param('pitch_velocity_max_out', args.max_torque)
        set_param('pitch_velocity_max_iout', 0.0)  # 只要 P + 前馈，辨识要干净
        set_param('pitch_angle_max_out', 15.0)
        set_param('max_torque_slew_nm_s', args.torque_slew)
        set_param('aim_max_slew_pitch_rad_s', abs(args.ramp_rate))  # 斜坡由节点限速实现
        set_param('init_timeout_sec', 3.0)
        set_param('require_arm_cycle', False)
        print('>>> 3 秒后允许 pitch 输出。', flush=True)
        node.spin(3.0)
        set_param('enable_output', True)
        enabled = True
        node.wait_for(lambda: node.state is not None and node.state.output_active, 30.0, 'output active')
        node.wait_for(lambda: node.state is not None and node.state.initialized, 10.0, 'initialized')
        node.spin(0.5)

        base = float(node.state.pitch)
        print(f'>>> 起点 ctrl_pitch={base:+.4f} rad；先静态保持 2 秒测零力矩基线。', flush=True)
        rows = node.hold(base, 2.0)

        up_sec = abs(args.span) / abs(args.ramp_rate) + 1.0
        target = base + args.span
        print(f'>>> 斜坡到 {target:+.4f} rad（{args.ramp_rate:.3f} rad/s，约 {up_sec:.0f} 秒），'
              f'力矩上限 {args.max_torque:.2f} N*m，力矩变化率 {args.torque_slew:.2f} N*m/s', flush=True)
        stall = {'t': None, 'last': 0.0}

        def guard(r):
            if abs(r[3]) > args.abort_vel:
                print(f'!! 角速度 {r[3]:+.3f} rad/s 超限', flush=True)
                return True
            if abs(r[5] * TORQUE_PER_RAW) > 0.97 * args.max_torque:
                if stall['t'] is None:
                    stall['t'] = r[0]
                    print('!! 力矩已经到上限（可能抬不起来），继续观察…', flush=True)
                elif r[0] - stall['t'] > args.stall_sec:
                    print('!! 在上限力矩下卡住超过 %.1f 秒，判定抬不起来，停输出' % args.stall_sec, flush=True)
                    return True
            else:
                stall['t'] = None
            return False

        up_rows = node.hold(target, up_sec, guard=guard)
        print('>>> 回程（同样慢速）。', flush=True)
        stall['t'] = None
        down_rows = node.hold(base, up_sec, guard=guard)
        node.stop_signal()
        node.spin(0.3)

        all_rows = rows + up_rows + down_rows
        with open(args.out, 'w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(['t_mono', 'ctrl_pitch', 'ref_pitch', 'pitch_vel',
                        'motor_pitch', 'raw_current', 'torque_nm', 'active'])
            w.writerows(all_rows)

        # 准静态点：|v| 小，取每个角度区间的中位力矩
        bins = {}
        for r in all_rows:
            if abs(r[3]) > 0.05:
                continue
            th, tau = r[1], r[6]
            k = round(th / 0.05) * 0.05
            bins.setdefault(k, []).append(tau)
        pts = sorted((k, statistics.median(v)) for k, v in bins.items() if len(v) >= 5)
        print('[结果] 角度 -> 保持力矩（准静态中位数，负值=向上托）')
        for th, tau in pts:
            print(f'    pitch={th:+.3f} rad   tau={tau:+.4f} N*m  (n={len(bins[round(th / 0.05) * 0.05])})')
        f = fit(pts)
        if f:
            a, b = f
            print(f'[结果] 拟合 tau_g(theta) = {a:+.4f}*cos(theta) + {b:+.4f}*sin(theta)')
            print(f'[结果] 填参数: pitch_gravity_ff_cos={a:.4f}  pitch_gravity_ff_sin={b:.4f}')
            print(f'[结果] 残差示例: theta=0 -> {a:+.4f} N*m；theta=±0.6 -> '
                  f'{a * math.cos(0.6) + b * math.sin(0.6):+.4f} / {a * math.cos(0.6) - b * math.sin(0.6):+.4f}')
        else:
            print('[结果] 静态点太少，拟合失败（把 --ramp-rate 调更小再试）')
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
        for k, v in (('bench_no_rc', False), ('require_arm_cycle', True)):
            try:
                set_param(k, v)
            except Exception:
                pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
