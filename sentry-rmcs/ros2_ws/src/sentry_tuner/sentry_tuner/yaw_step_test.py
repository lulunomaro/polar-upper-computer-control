#!/usr/bin/env python3
"""yaw 注入式阶跃/辨识（对齐 pitch_step_test 的坐标契约）。

为什么重写：旧 yaw_return_test 靠 INIT 把**电机编码器角**当目标，而云台位置环
在 IMU 模式下用的是**控制坐标**（attitude.yaw - 启动锁存零位），两者不同坐标系;
实测表现为"要求动 0.08 rad、yaw 却以 5.3 rad/s 连续转一大圈不收敛"。

本脚本：
  * 注入 LoopSignal(gimbal_yaw_angle)，目标 = 基线(控制坐标 state.yaw) ± step
  * 目标与判定全部在控制坐标；记录原始 IMU/电机角仅作参考
  * 斜坡由控制器 aim_max_slew_rad_s 实现（脚本设成 --ramp-rate）
  * 保护：误差超 --max-err / 角速度超 --max-vel / 电流超 --max-current -> 立即停
  * finally 无条件恢复 enable_output=false / bench_no_rc=false / require_arm_cycle=true
"""
import argparse, math, statistics, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sentry_msgs.msg import Attitude, DjiMotorStateArray, GimbalState, LoopSignal

from sentry_tuner.bench_common import (CTRL, is_finite, require_finite, restore_params,
                                       restore_safe_params, set_param, snapshot_params,
                                       safe_fmean, safe_max_abs, wrap_pi)

LOOP = "gimbal_yaw_angle"


class YawStep(Node):
    def __init__(self):
        super().__init__("yaw_step_test")
        self.state = self.attitude = None
        self.motors = {}
        self.create_subscription(GimbalState, "/sentry/gimbal/state",
                                 lambda m: setattr(self, "state", m), qos_profile_sensor_data)
        self.create_subscription(Attitude, "/sentry/attitude",
                                 lambda m: setattr(self, "attitude", m), qos_profile_sensor_data)
        self.create_subscription(DjiMotorStateArray, "/sentry/motors", self.on_motors,
                                 qos_profile_sensor_data)
        self.sig = self.create_publisher(LoopSignal, "/sentry/test/loop_signal", QoSProfile(depth=10))

    def on_motors(self, msg):
        for m in msg.motors:
            if m.can_bus == 2 and m.motor_type == 2 and m.motor_id in (1, 2):
                self.motors[m.motor_id] = m

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.005)

    def wait(self, pred, timeout, label):
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
            if pred():
                return True
        raise RuntimeError(f"timeout waiting for {label}")

    def row(self):
        if self.state is None or 1 not in self.motors or self.attitude is None:
            return None
        y = self.motors[1]
        return [time.monotonic(), float(self.state.yaw), float(self.state.ref_yaw),
                float(self.attitude.yaw), float(self.state.yaw_velocity),
                float(y.angle), float(y.raw_current),
                1 if self.state.output_active else 0]

    def hold(self, value, seconds, rate=50.0, guard=None):
        rows, send = [], float(value)
        end = time.monotonic() + seconds
        period, next_pub = 1.0 / rate, time.monotonic()
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.002)
            now = time.monotonic()
            if now >= next_pub:
                m = LoopSignal()
                m.header.stamp = self.get_clock().now().to_msg()
                m.loop = LOOP
                m.signal = send
                m.enable = True
                self.sig.publish(m)
                next_pub = now + period
            r = self.row()
            if r is not None:
                rows.append(r)
                if guard and guard(r):
                    self.stop_signal()
                    break
        return rows

    def stop_signal(self):
        for _ in range(3):
            m = LoopSignal()
            m.header.stamp = self.get_clock().now().to_msg()
            m.loop = LOOP
            m.signal = 0.0
            m.enable = False
            self.sig.publish(m)
            self.spin(0.05)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--step", type=float, default=0.3, help="控制坐标目标增量 [rad]")
    ap.add_argument("--torque", type=float, default=1.0)
    ap.add_argument("--ramp-rate", type=float, default=0.3, help="参考角斜坡 [rad/s]")
    ap.add_argument("--torque-slew", type=float, default=2.0)
    ap.add_argument("--max-err", type=float, default=0.5)
    ap.add_argument("--max-vel", type=float, default=3.0)
    ap.add_argument("--max-current", type=float, default=9000.0)
    ap.add_argument("--hold", type=float, default=3.0)
    ap.add_argument("--yaw-vel-kp", type=float, default=None, help="覆盖 yaw_velocity_kp（不填=用现值）")
    ap.add_argument("--yaw-vel-kd", type=float, default=None, help="覆盖 yaw_velocity_kd")
    ap.add_argument("--yaw-angle-kp", type=float, default=None, help="覆盖 yaw_angle_kp")
    ap.add_argument("--out", default="/tmp/yaw_step_test.csv")
    ap.add_argument("--confirm-bench", action="store_true")
    ap.add_argument("--no-rc", action="store_true")
    ap.add_argument("--bench-sc", type=int, default=3, help="模拟 SC 档位（3=中档=IMU 手动）")
    args = ap.parse_args()
    if not args.confirm_bench:
        raise SystemExit("refusing to move motors without --confirm-bench")
    for name, val, lo, hi in (("--step", abs(args.step), 0.02, 1.2),
                              ("--torque", args.torque, 0.05, 2.0),
                              ("--ramp-rate", args.ramp_rate, 0.05, 3.0)):
        require_finite(name, val, lo=lo, hi=hi)

    rclpy.init()
    node = YawStep()
    enabled = False
    snap = None
    try:
        node.wait(lambda: node.state is not None, 60.0, "gimbal state")
        node.wait(lambda: 1 in node.motors, 10.0, "yaw motor")
        snap = snapshot_params(["max_gimbal_torque", "yaw_velocity_max_out",
                                "pitch_velocity_max_out", "max_torque_slew_nm_s",
                                "aim_max_slew_rad_s", "yaw_velocity_kp", "yaw_velocity_kd", "yaw_angle_kp",
                                "yaw_angle_max_out", "require_arm_cycle"], target=CTRL)
        if args.no_rc:
            print(f">>> 台架旁路：bench_no_rc=true + bench_sw_sc={args.bench_sc}", flush=True)
            set_param("bench_no_rc", True)
            set_param("bench_sw_sc", int(args.bench_sc))
        else:
            node.wait(lambda: True, 0.1, "rc")
        set_param("pitch_output_sign", 0.0)          # 只动 yaw
        set_param("yaw_output_sign", 1.0)
        set_param("max_gimbal_torque", args.torque)
        set_param("yaw_velocity_max_out", args.torque)
        set_param("max_torque_slew_nm_s", args.torque_slew)
        set_param("aim_max_slew_rad_s", args.ramp_rate)
        if args.yaw_vel_kp is not None:
            set_param("yaw_velocity_kp", args.yaw_vel_kp)
        if args.yaw_vel_kd is not None:
            set_param("yaw_velocity_kd", args.yaw_vel_kd)
        if args.yaw_angle_kp is not None:
            set_param("yaw_angle_kp", args.yaw_angle_kp)
        set_param("require_arm_cycle", False)
        set_param("enable_output", True)
        enabled = True
        node.wait(lambda: node.state.output_active, 15.0, "output active")
        node.spin(1.0)

        base = float(node.state.yaw)
        print(f">>> 控制坐标基线 yaw={base:+.4f} rad，目标 {base + args.step:+.4f}（斜坡 {args.ramp_rate} rad/s）",
              flush=True)
        stall = {"t": None}

        def guard(r):
            if abs(r[4]) > args.max_vel or abs(r[5] * 0.0) > 0:
                pass
            if abs(r[4]) > args.max_vel:
                print(f"!! 角速度 {r[4]:+.3f} rad/s 超限", flush=True)
                return True
            if abs(r[6]) > args.max_current:
                print(f"!! 电流 {r[6]:+.0f} raw 超限", flush=True)
                return True
            if abs(wrap_pi(r[1] - (base + args.step))) > args.max_err:
                print("!! 跟踪误差超限", flush=True)
                return True
            return False

        rows = node.hold(base + args.step, max(2.0, abs(args.step) / args.ramp_rate + 1.5), guard=guard)
        node.hold(base, args.hold, guard=guard)
        node.stop_signal()
        node.spin(0.3)

        import csv
        with open(args.out, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t_mono", "ctrl_yaw", "ref_yaw", "imu_yaw_raw", "ctrl_yaw_vel",
                        "motor_yaw_angle", "motor_yaw_current_raw", "active"])
            w.writerows(rows)
        fin = rows[-1][1] if rows else float("nan")
        print(f"[result] base={base:+.4f} final={fin:+.4f} reached={fin - base:+.4f} rad", flush=True)
        mot0 = rows[0][5] if rows else float("nan")
        mot1 = rows[-1][5] if rows else float("nan")
        print(f"[result] motor_yaw {mot0:+.4f} -> {mot1:+.4f}  Δmotor={mot1 - mot0:+.4f} rad"
              f"（Δctrl 与 Δmotor 反号 => 底盘被反作用带着转，不是环路反）", flush=True)
        print(f"[result] max|vel|={safe_max_abs(r[4] for r in rows):.3f} rad/s "
              f"max|I|={safe_max_abs(r[6] for r in rows):.0f} raw "
              f"({safe_max_abs(r[6] for r in rows) * 7.41e-5:.3f} N*m)", flush=True)
        print(f"[result] 静摩擦脱开估计 = max|I| 对应力矩（yaw 无重力负载，可当摩擦上界）", flush=True)
        err = abs(wrap_pi(fin - (base + args.step))) if rows else float("nan")
        print(f"[verdict] reached_ok={err < 0.1} settle_err={err:.4f} rad", flush=True)
        print(f"[csv] {args.out}", flush=True)
    finally:
        try:
            node.stop_signal()
        except Exception:
            pass
        if enabled:
            try:
                set_param("enable_output", False)
            except Exception as e:
                print(f"[warn] {e}", flush=True)
        if snap:
            try:
                restore_params(snap, target=CTRL)
            except Exception as e:
                print(f"[warn] restore {e}", flush=True)
        try:
            restore_safe_params(target=CTRL)
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
