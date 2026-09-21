#!/usr/bin/env python3
"""Yaw-only return-to-center test.

Important coordinate distinction
--------------------------------
``--target-yaw-mid`` is a *GM6020 motor encoder angle*, not an IMU yaw and not
``GimbalState.yaw``.  During INIT the controller drives ``motor_yaw`` toward
``yaw_mid`` and then latches the IMU zero, so this is the one target that can
be compared directly with ``motor_yaw_angle`` (after ``wrap_pi``).  The CSV
also records the controller-coordinate ``ctrl_yaw`` for diagnostics; it is not
used as the target.

The script uses a torque slew limit, waits for the controller state before
setting parameters, and unconditionally disarms in ``finally``.
"""
import argparse
import csv
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sentry_msgs.msg import Attitude, DjiMotorStateArray, GimbalState, RemoteControl

try:
    from sentry_tuner.bench_common import (
        CTRL, is_finite, require_finite, restore_params, restore_safe_params, snapshot_params, safe_max_abs,
        summarize_sign_changes, set_param, wait_for, wrap_pi,
    )
except ImportError:
    from bench_common import (  # type: ignore
        CTRL, is_finite, require_finite, restore_params, restore_safe_params, snapshot_params, safe_max_abs,
        summarize_sign_changes, set_param, wait_for, wrap_pi,
    )


class YawReturnTest(Node):
    def __init__(self):
        super().__init__("yaw_return_test")
        self.rc = None
        self.state = None
        self.attitude = None
        self.motors = {}
        self.create_subscription(RemoteControl, "/sentry/remote_control",
                                 lambda m: setattr(self, "rc", m), qos_profile_sensor_data)
        self.create_subscription(GimbalState, "/sentry/gimbal/state",
                                 lambda m: setattr(self, "state", m), qos_profile_sensor_data)
        self.create_subscription(Attitude, "/sentry/attitude",
                                 lambda m: setattr(self, "attitude", m), qos_profile_sensor_data)
        self.create_subscription(DjiMotorStateArray, "/sentry/motors",
                                 self.on_motors, qos_profile_sensor_data)

    def on_motors(self, msg):
        for m in msg.motors:
            if (m.can_bus == 2 and m.motor_type == 2 and
                    m.motor_id in (1, 2) and m.online):
                self.motors[m.motor_id] = m

    def spin(self, seconds):
        end = time.monotonic() + max(0.0, seconds)
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.005)

    def wait(self, pred, timeout, label):
        return wait_for(pred, timeout, label,
                        spin=lambda dt: rclpy.spin_once(self, timeout_sec=dt))

    def row(self):
        if self.state is None or self.attitude is None or 1 not in self.motors or 2 not in self.motors:
            return None
        yaw = self.motors[1]
        pitch = self.motors[2]
        a = self.attitude
        values = (self.state.yaw, self.state.pitch, a.yaw, a.pitch,
                  a.yaw_vel, a.pitch_vel, yaw.angle, pitch.angle,
                  yaw.velocity, pitch.velocity, yaw.raw_current, pitch.raw_current)
        if not all(is_finite(v) for v in values):
            return None
        return [time.monotonic(), float(self.state.yaw), float(self.state.pitch),
                float(a.yaw), float(a.pitch), float(a.yaw_vel), float(a.pitch_vel),
                float(yaw.angle), float(pitch.angle), float(yaw.velocity),
                float(pitch.velocity), float(yaw.raw_current), float(pitch.raw_current),
                int(self.state.mode), bool(self.state.output_active),
                bool(self.state.output_armed), bool(self.state.initialized)]


def main():
    ap = argparse.ArgumentParser(description="Yaw-only motor-angle return test")
    ap.add_argument("--target-yaw-mid", type=float, required=True,
                    help="target MOTOR yaw encoder angle [rad], not IMU yaw")
    ap.add_argument("--duration", type=float, default=5.0)
    ap.add_argument("--max-torque", type=float, default=0.25)
    # 角度环速度参考上限 [rad/s]：太大时大角度回中会冲过头（实测 13 会超调 ~3 rad）
    ap.add_argument("--angle-max-out", type=float, default=5.0)
    ap.add_argument("--torque-slew", type=float, default=1.0, help="torque slew limit [N*m/s]")
    ap.add_argument("--yaw-iout", type=float, default=0.05)
    ap.add_argument("--guard-error", type=float, default=3.0,
                    help="abort if |wrap(motor_yaw-target)| exceeds this [rad]")
    ap.add_argument("--abort-vel", type=float, default=15.0, help="motor yaw speed guard [rad/s]")
    ap.add_argument("--max-current", type=float, default=8000.0, help="raw GM6020 电流守卫（原 2500=0.19N*m 小于 yaw 静摩擦，会误拦）")
    ap.add_argument("--out", default="/tmp/yaw_return_test.csv")
    ap.add_argument("--confirm-bench", action="store_true")
    ap.add_argument("--no-rc", action="store_true")
    args = ap.parse_args()

    if not args.confirm_bench:
        raise SystemExit("refusing to move motors without --confirm-bench")
    require_finite("--target-yaw-mid", args.target_yaw_mid)
    require_finite("--duration", args.duration, lo=0.2, hi=60.0)
    require_finite("--max-torque", args.max_torque, lo=0.0, hi=1.0, allow_zero=False)
    require_finite("--torque-slew", args.torque_slew, lo=0.01, hi=20.0)
    require_finite("--yaw-iout", args.yaw_iout, lo=0.0, hi=2.0)
    require_finite("--guard-error", args.guard_error, lo=0.05, hi=6.0)
    require_finite("--abort-vel", args.abort_vel, lo=0.1, hi=50.0)
    require_finite("--max-current", args.max_current, lo=1.0, hi=30000.0)

    rclpy.init()
    node = YawReturnTest()
    snapshot: dict[str, object] = {}
    aborted = False
    try:
        node.wait(lambda: node.rc is not None, 5.0, "remote control")
        node.wait(lambda: node.attitude is not None, 5.0, "attitude")
        node.wait(lambda: 1 in node.motors and 2 in node.motors, 5.0, "gimbal motors")
        node.wait(lambda: node.state is not None, 15.0, "gimbal controller state")
        if node.state.initialized:
            raise RuntimeError(
                "gimbal controller is already initialized; restart the gimbal node "
                "before this test so yaw_mid/pitch_mid INIT semantics are valid")
        snapshot = snapshot_params(["yaw_output_sign", "pitch_output_sign", "yaw_mid", "pitch_mid",
             "max_gimbal_torque", "yaw_velocity_max_out", "pitch_velocity_max_out",
             "pitch_velocity_kp", "yaw_velocity_max_iout", "pitch_velocity_max_iout",
             "yaw_angle_max_out", "pitch_angle_max_out", "init_timeout_sec",
             "max_torque_slew_nm_s", "aim_max_slew_pitch_rad_s",
             "pitch_gravity_ff_cos", "pitch_gravity_ff_sin"], target=CTRL)

        if args.no_rc:
            print(">>> bench_no_rc=true: skipping RC check (bench only)", flush=True)
            set_param("bench_no_rc", True)
        else:
            print(">>> keep SC in middle (s0=3), waiting up to 30 s", flush=True)
            node.wait(lambda: node.rc.s[0] == 3, 30.0, "SC middle (s0=3)")
            set_param("bench_no_rc", False)

        pitch_mid = require_finite("pitch_mid", node.motors[2].angle)
        start_motor_yaw = require_finite("start motor yaw", node.motors[1].angle)
        target = require_finite("target motor yaw", args.target_yaw_mid)
        print(f">>> target is MOTOR yaw: current={start_motor_yaw:+.4f} target={target:+.4f} rad", flush=True)

        set_param("yaw_output_sign", 1.0)
        set_param("pitch_output_sign", 0.0)
        set_param("pitch_mid", pitch_mid)
        set_param("yaw_mid", target)
        set_param("max_gimbal_torque", args.max_torque)
        set_param("yaw_velocity_max_out", args.max_torque)
        set_param("pitch_velocity_max_out", args.max_torque)
        set_param("yaw_velocity_max_iout", args.yaw_iout)
        set_param("pitch_velocity_max_iout", 0.0)
        set_param("yaw_angle_max_out", args.angle_max_out)
        set_param("pitch_angle_max_out", 15.0)
        set_param("max_torque_slew_nm_s", args.torque_slew)
        set_param("init_timeout_sec", 3.0)
        set_param("require_arm_cycle", False)
        print(">>> 3 s before output enable", flush=True)
        node.spin(3.0)
        set_param("enable_output", True)
        node.wait(lambda: node.state is not None and node.state.output_active, 30.0,
                  "yaw output active")
        node.wait(lambda: node.state is not None and node.state.initialized, 10.0,
                  "gimbal initialized")
        node.spin(0.3)

        rows = []
        deadline = time.monotonic() + args.duration
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.005)
            row = node.row()
            if row is None:
                continue
            rows.append(row)
            if not all(is_finite(v) for v in row[1:13]):
                print("[abort] non-finite telemetry; disabling output", flush=True)
                aborted = True
                break
            if not row[14]:
                print("[abort] controller output_active=false", flush=True)
                aborted = True
                break
            error = wrap_pi(row[7] - target)
            if abs(error) > args.guard_error:
                print(f"[abort] motor yaw error {error:+.4f} rad exceeds "
                      f"guard {args.guard_error:.3f}", flush=True)
                aborted = True
                break
            if abs(row[9]) > args.abort_vel:
                print(f"[abort] motor yaw speed {row[9]:+.4f} rad/s", flush=True)
                aborted = True
                break
            if abs(row[11]) > args.max_current:
                print(f"[abort] yaw motor current {row[11]:+.1f} raw", flush=True)
                aborted = True
                break
        if aborted:
            try:
                set_param("enable_output", False)
            except Exception:
                pass

        with open(args.out, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow([
                "t_mono", "ctrl_yaw", "ctrl_pitch",
                "imu_yaw_raw", "imu_pitch_raw", "imu_yaw_vel_raw", "imu_pitch_vel_raw",
                "motor_yaw_angle", "motor_pitch_angle", "motor_yaw_vel", "motor_pitch_vel",
                "motor_yaw_current_raw", "motor_pitch_current_raw",
                "mode", "active", "armed", "initialized",
            ])
            w.writerows(rows)

        if not rows:
            raise RuntimeError("no samples collected while output was active")
        start = rows[0][7]
        end = rows[-1][7]
        error0 = wrap_pi(start - target)
        error1 = wrap_pi(end - target)
        max_speed = safe_max_abs(r[9] for r in rows)
        transitions = summarize_sign_changes(r[9] for r in rows)
        max_current = safe_max_abs(r[11] for r in rows)
        print(f"[result] motor_yaw start={start:+.4f} end={end:+.4f} target={target:+.4f}", flush=True)
        print(f"[result] motor error {error0:+.4f} -> {error1:+.4f} rad", flush=True)
        print(f"[result] max_speed={max_speed:.4f} sign_changes={transitions} "
              f"max_current={max_current:.0f}", flush=True)
        improved = abs(error1) + 0.01 < abs(error0)
        stable = is_finite(max_speed) and transitions <= 5 and max_speed <= 2.0
        crossed = error0 * error1 < 0.0
        print(f"[verdict] improved={improved} stable={stable} "
              f"crossed_target={crossed} aborted={aborted}", flush=True)
        print(f"[csv] {args.out}", flush=True)
        return 2 if aborted else 0
    finally:
        try:
            set_param("enable_output", False)
        except Exception:
            pass
        restore_params(snapshot, target=CTRL)
        restore_safe_params(target=CTRL)
        try:
            node.destroy_node()
        except Exception:
            pass
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
