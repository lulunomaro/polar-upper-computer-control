#!/usr/bin/env python3
"""Bounded open-loop GM6020 torque polarity probe.

This tool bypasses ``gimbal_controller`` and publishes directly to
``/sentry/gimbal/motor_commands``.  It therefore refuses to run while a
gimbal controller state publisher is present, ramps torque instead of
applying a raw step, and always sends zero torque in ``finally``.

All recorded IMU columns are explicitly the raw ``/sentry/attitude`` values.
"""
import argparse
import csv
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sentry_msgs.msg import (Attitude, DjiMotorState, DjiMotorStateArray,
                             MotorCommand, MotorCommandArray)

try:
    from sentry_tuner.bench_common import (
        is_finite, require_finite, safe_fmean,
    )
except ImportError:
    from bench_common import (  # type: ignore
        is_finite, require_finite, safe_fmean,
    )


class OpenLoopProbe(Node):
    def __init__(self):
        super().__init__("gimbal_open_loop_probe")
        self.attitude = None
        self.target_motor = None
        self.target_id = 1
        self.create_subscription(Attitude, "/sentry/attitude",
                                 self.on_attitude, qos_profile_sensor_data)
        self.create_subscription(DjiMotorStateArray, "/sentry/motors",
                                 self.on_motors, qos_profile_sensor_data)
        self.pub = self.create_publisher(
            MotorCommandArray, "/sentry/gimbal/motor_commands", QoSProfile(depth=10))

    def on_attitude(self, msg):
        self.attitude = msg

    def on_motors(self, msg):
        for motor in msg.motors:
            if (motor.can_bus == 2 and motor.motor_type == DjiMotorState.TYPE_M6020 and
                    motor.motor_id == self.target_id and motor.online):
                self.target_motor = motor

    def spin_for(self, seconds):
        deadline = time.monotonic() + max(0.0, seconds)
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.002)

    def row(self):
        if self.attitude is None or self.target_motor is None:
            return None
        a = self.attitude
        m = self.target_motor
        values = (a.yaw, a.pitch, a.yaw_vel, a.pitch_vel,
                  m.angle, m.velocity, m.raw_current, m.raw_rpm)
        if not all(is_finite(v) for v in values):
            return None
        return [time.monotonic(), float(a.yaw), float(a.pitch),
                float(a.yaw_vel), float(a.pitch_vel), float(m.angle),
                float(m.velocity), float(m.raw_current), float(m.raw_rpm)]

    def publish_cmd(self, torque):
        msg = MotorCommandArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        cmd = MotorCommand()
        cmd.can_bus = 2
        cmd.motor_type = DjiMotorState.TYPE_M6020
        cmd.motor_id = self.target_id
        cmd.control_torque = float(torque)
        msg.commands.append(cmd)
        self.pub.publish(msg)

    def run_segment(self, torque, seconds, *, rate=200.0, slew=2.0, phase="run"):
        """Publish a ramped torque while recording the response concurrently."""
        torque = require_finite("torque", torque)
        seconds = require_finite("seconds", seconds, lo=0.0, allow_zero=False)
        rate = require_finite("rate", rate, lo=1.0, hi=500.0)
        slew = require_finite("slew", slew, lo=0.01, hi=100.0)
        period = 1.0 / rate
        ramp_sec = abs(torque) / slew if slew > 0.0 else 0.0
        ramp_sec = min(ramp_sec, seconds)
        t0 = time.monotonic()
        deadline = t0 + seconds
        next_pub = t0
        rows = []
        while rclpy.ok() and time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_pub:
                elapsed = now - t0
                frac = min(1.0, elapsed / ramp_sec) if ramp_sec > 0.0 else 1.0
                self.publish_cmd(torque * frac)
                next_pub = now + period
            rclpy.spin_once(self, timeout_sec=min(period, 0.002))
            row = self.row()
            if row is not None:
                rows.append([phase] + row)
        return rows


def mean_index(rows, idx):
    return safe_fmean(r[idx] for r in rows)


def show(label, rows):
    print(
        f"{label:8s} imu_yaw_raw={mean_index(rows, 2):+.4f} "
        f"imu_pitch_raw={mean_index(rows, 3):+.4f} "
        f"imu_yaw_vel_raw={mean_index(rows, 4):+.4f} "
        f"imu_pitch_vel_raw={mean_index(rows, 5):+.4f} "
        f"motor_angle={mean_index(rows, 6):+.4f} "
        f"motor_vel={mean_index(rows, 7):+.4f} "
        f"raw_current={mean_index(rows, 8):+.1f} "
        f"raw_rpm={mean_index(rows, 9):+.1f}", flush=True)


def main():
    ap = argparse.ArgumentParser(description="Bounded open-loop gimbal polarity probe")
    ap.add_argument("--axis", choices=["yaw", "pitch"], required=True)
    ap.add_argument("--torque", type=float, required=True)
    ap.add_argument("--duration", type=float, default=0.20)
    ap.add_argument("--rate", type=float, default=200.0)
    ap.add_argument("--slew", type=float, default=2.0, help="torque ramp [N*m/s]")
    ap.add_argument("--out", default="")
    ap.add_argument("--confirm", action="store_true")
    ap.add_argument("--yes", action="store_true")
    args = ap.parse_args()

    if not args.confirm:
        raise SystemExit("refusing to move motors without --confirm; keep the robot supported")
    require_finite("--torque", args.torque)
    require_finite("--duration", args.duration, lo=0.02, hi=2.0)
    require_finite("--rate", args.rate, lo=10.0, hi=500.0)
    require_finite("--slew", args.slew, lo=0.01, hi=50.0)
    limit = 0.50 if args.axis == "yaw" else 2.223
    if abs(args.torque) > limit:
        raise SystemExit(f"torque must be finite and |torque| <= {limit:.2f} N*m for {args.axis}")
    if not args.yes:
        raise SystemExit("also pass --yes after physically supporting the gimbal")

    rclpy.init()
    node = OpenLoopProbe()
    node.target_id = 1 if args.axis == "yaw" else 2
    try:
        node.spin_for(1.0)
        # Open-loop commands are only safe when no closed-loop controller is
        # publishing to the same command topic.  Fail closed, do not race it.
        if node.count_publishers("/sentry/gimbal/state") > 0:
            raise SystemExit("gimbal_controller is running; stop it before open-loop probe")
        if node.attitude is None or node.target_motor is None:
            raise SystemExit("missing /sentry/attitude or target motor feedback")

        print(f"axis={args.axis} motor_id={node.target_id} torque={args.torque:+.4f} N*m "
              f"duration={args.duration:.3f}s slew={args.slew:.2f} N*m/s", flush=True)
        baseline = node.run_segment(0.0, 0.30, rate=args.rate, slew=args.slew, phase="baseline")
        show("baseline", baseline)
        during = node.run_segment(args.torque, args.duration, rate=args.rate,
                                  slew=args.slew, phase="during")
        show("during", during)
        after = node.run_segment(0.0, 1.0, rate=args.rate, slew=args.slew, phase="after")
        show("after", after)

        all_rows = baseline + during + after
        if args.out:
            with open(args.out, "w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["phase", "t_mono", "imu_yaw_raw", "imu_pitch_raw",
                            "imu_yaw_vel_raw", "imu_pitch_vel_raw", "motor_angle",
                            "motor_velocity", "motor_current_raw", "motor_rpm"])
                w.writerows(all_rows)
            print(f"[csv] {args.out}", flush=True)

        dy = mean_index(during, 2) - mean_index(baseline, 2)
        dp = mean_index(during, 3) - mean_index(baseline, 3)
        print(f"delta_imu_yaw_raw={dy:+.4f} delta_imu_pitch_raw={dp:+.4f}", flush=True)
        return 0
    finally:
        # Always clear the direct command.  Repeat it several times so a
        # dropped best-effort message cannot leave a fresh non-zero command.
        try:
            for _ in range(10):
                if not rclpy.ok():
                    break
                node.publish_cmd(0.0)
                rclpy.spin_once(node, timeout_sec=0.01)
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
