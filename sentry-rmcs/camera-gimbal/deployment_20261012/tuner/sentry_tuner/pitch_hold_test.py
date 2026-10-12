#!/usr/bin/env python3
"""Pitch-only gravity-hold test with explicit coordinate records.

The controller is initialized with ``pitch_mid`` equal to the current motor
angle, so the requested control-coordinate target is the current pose.  The
CSV therefore contains both ``ctrl_pitch`` (controller coordinates used by
the loop) and ``imu_pitch_raw`` (raw /sentry/attitude.pitch) so a later reader
can never confuse the two.  Torque is slew-limited and a guard cuts output if
the joint drifts or the feedback becomes non-finite.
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
        CTRL, is_finite, require_finite, restore_params, restore_safe_params, snapshot_params, safe_fmean,
        safe_max_abs, summarize_sign_changes, set_param, wait_for,
    )
except ImportError:
    from bench_common import (  # type: ignore
        CTRL, is_finite, require_finite, restore_params, restore_safe_params, snapshot_params, safe_fmean,
        safe_max_abs, summarize_sign_changes, set_param, wait_for,
    )


class PitchHoldTest(Node):
    def __init__(self):
        super().__init__("pitch_hold_test")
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
        y, p = self.motors[1], self.motors[2]
        a = self.attitude
        values = (self.state.yaw, self.state.pitch, a.yaw, a.pitch,
                  a.yaw_vel, a.pitch_vel, y.angle, p.angle,
                  y.raw_current, p.raw_current)
        if not all(is_finite(v) for v in values):
            return None
        return [time.monotonic(), float(self.state.yaw), float(self.state.pitch),
                float(a.yaw), float(a.pitch), float(a.yaw_vel), float(a.pitch_vel),
                float(y.angle), float(p.angle), float(y.raw_current),
                float(p.raw_current), int(self.state.mode), bool(self.state.output_active),
                bool(self.state.output_armed), bool(self.state.initialized)]


def main():
    ap = argparse.ArgumentParser(description="Pitch gravity-hold test")
    ap.add_argument("--duration", type=float, default=5.0)
    ap.add_argument("--max-torque", type=float, default=0.5)
    ap.add_argument("--torque-slew", type=float, default=1.0, help="torque slew limit [N*m/s]")
    ap.add_argument("--guard-tol", type=float, default=0.25, help="ctrl_pitch guard [rad]")
    ap.add_argument("--abort-vel", type=float, default=0.5, help="raw pitch velocity guard [rad/s]")
    ap.add_argument("--max-current", type=float, default=2500.0, help="raw GM6020 current guard")
    ap.add_argument("--out", default="/tmp/pitch_hold_test.csv")
    ap.add_argument("--confirm-bench", action="store_true")
    ap.add_argument("--no-rc", action="store_true")
    args = ap.parse_args()

    if not args.confirm_bench:
        raise SystemExit("refusing to move motors without --confirm-bench")
    require_finite("--duration", args.duration, lo=0.2, hi=60.0)
    require_finite("--max-torque", args.max_torque, lo=0.0, hi=0.5, allow_zero=False)
    require_finite("--torque-slew", args.torque_slew, lo=0.01, hi=20.0)
    require_finite("--guard-tol", args.guard_tol, lo=0.01, hi=1.0)
    require_finite("--abort-vel", args.abort_vel, lo=0.01, hi=10.0)
    require_finite("--max-current", args.max_current, lo=1.0, hi=30000.0)

    rclpy.init()
    node = PitchHoldTest()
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

        yaw_mid = require_finite("yaw_mid", node.motors[1].angle)
        pitch_mid = require_finite("pitch_mid", node.motors[2].angle)
        set_param("yaw_output_sign", 0.0)
        set_param("pitch_output_sign", 1.0)
        set_param("yaw_mid", yaw_mid)
        set_param("pitch_mid", pitch_mid)
        set_param("max_gimbal_torque", args.max_torque)
        set_param("yaw_velocity_max_out", args.max_torque)
        set_param("pitch_velocity_max_out", args.max_torque)
        set_param("yaw_velocity_max_iout", 0.0)
        set_param("pitch_velocity_max_iout", 0.02)
        set_param("yaw_angle_max_out", 13.0)
        set_param("pitch_angle_max_out", 15.0)
        set_param("max_torque_slew_nm_s", args.torque_slew)
        set_param("init_timeout_sec", 3.0)
        set_param("require_arm_cycle", False)
        print(">>> 3 s before output enable", flush=True)
        node.spin(3.0)
        set_param("enable_output", True)
        node.wait(lambda: node.state is not None and node.state.output_active, 30.0,
                  "output active")
        node.wait(lambda: node.state is not None and node.state.initialized, 10.0,
                  "gimbal initialized")
        node.spin(0.3)

        first = node.row()
        if first is None:
            raise RuntimeError("no finite telemetry at test start")
        start_ctrl_pitch = first[2]
        start_imu_pitch = first[4]
        start_motor_pitch = first[8]
        motor_guard = min(1.0, args.guard_tol * 1.5 + 0.1)
        print(f">>> hold start: ctrl_pitch={start_ctrl_pitch:+.4f} "
              f"imu_pitch_raw={start_imu_pitch:+.4f} motor_pitch={start_motor_pitch:+.4f}", flush=True)

        rows = []
        deadline = time.monotonic() + args.duration
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.005)
            row = node.row()
            if row is None:
                continue
            rows.append(row)
            if not all(is_finite(v) for v in row[1:11]):
                print("[abort] non-finite telemetry; disabling output", flush=True)
                aborted = True
                break
            if not row[12]:
                print("[abort] controller output_active=false", flush=True)
                aborted = True
                break
            if abs(row[2] - start_ctrl_pitch) > args.guard_tol:
                print(f"[abort] ctrl_pitch drift {row[2] - start_ctrl_pitch:+.4f} rad", flush=True)
                aborted = True
                break
            if abs(row[8] - start_motor_pitch) > motor_guard:
                print(f"[abort] motor_pitch drift {row[8] - start_motor_pitch:+.4f} rad", flush=True)
                aborted = True
                break
            if abs(row[6]) > args.abort_vel:
                print(f"[abort] raw pitch velocity {row[6]:+.4f} rad/s", flush=True)
                aborted = True
                break
            if abs(row[10]) > args.max_current:
                print(f"[abort] motor current {row[10]:+.1f} raw", flush=True)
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
                "motor_yaw_angle", "motor_pitch_angle",
                "motor_yaw_current_raw", "motor_pitch_current_raw",
                "mode", "active", "armed", "initialized",
            ])
            w.writerows(rows)

        if not rows:
            raise RuntimeError("no samples collected while output was active")
        motor_start, motor_end = rows[0][8], rows[-1][8]
        imu_start, imu_end = rows[0][4], rows[-1][4]
        ctrl_start, ctrl_end = rows[0][2], rows[-1][2]
        max_speed = safe_max_abs(r[6] for r in rows)
        transitions = summarize_sign_changes(r[6] for r in rows)
        max_current = safe_max_abs(r[10] for r in rows)
        ctrl_drift = ctrl_end - ctrl_start
        imu_drift = imu_end - imu_start
        motor_drift = motor_end - motor_start
        print(f"[result] ctrl_pitch drift={ctrl_drift:+.4f} rad", flush=True)
        print(f"[result] imu_pitch_raw drift={imu_drift:+.4f} rad", flush=True)
        print(f"[result] motor_pitch drift={motor_drift:+.4f} rad", flush=True)
        print(f"[result] max_speed={max_speed:.4f} sign_changes={transitions} "
              f"max_current={max_current:.0f}", flush=True)
        held = abs(ctrl_drift) <= 0.05 and abs(imu_drift) <= 0.05
        stable = is_finite(max_speed) and transitions <= 5 and max_speed <= 0.5
        print(f"[verdict] held={held} stable={stable} aborted={aborted}", flush=True)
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
