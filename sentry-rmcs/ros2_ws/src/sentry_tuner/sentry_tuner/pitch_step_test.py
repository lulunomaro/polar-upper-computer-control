#!/usr/bin/env python3
"""Bounded pitch reference-response test using control-coordinate injection.

Coordinate contract
-------------------
* ``LoopSignal.signal`` overwrites the controller reference ``ref_pitch_``.
* ``GimbalState.pitch`` and ``ref_pitch`` are in the controller's control
  coordinates: ``attitude.pitch - imu_zero`` (the zero latched during INIT).
* ``/sentry/attitude.pitch`` is the raw IMU coordinate and differs from the
  control coordinate by that zero.  It is recorded only as ``imu_pitch_raw``.

The script ramps both the injected reference and the controller torque.  It
never enables output before the gimbal node has published state and completed
INIT/arming, and its ``finally`` block unconditionally forces the safe state.
"""
import argparse
import csv
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sentry_msgs.msg import Attitude, DjiMotorStateArray, GimbalState, LoopSignal, RemoteControl

try:  # installed ROS package
    from sentry_tuner.bench_common import (
        CTRL, is_finite, require_finite, restore_params, restore_safe_params, snapshot_params, safe_fmean,
        safe_max_abs, safe_max, safe_min, summarize_sign_changes, set_param,
        wait_for, wrap_pi,
    )
except ImportError:  # direct ``python3 pitch_step_test.py`` from this directory
    from bench_common import (  # type: ignore
        CTRL, is_finite, require_finite, restore_params, restore_safe_params, snapshot_params, safe_fmean,
        safe_max_abs, safe_max, safe_min, summarize_sign_changes, set_param,
        wait_for, wrap_pi,
    )

LOOP = "gimbal_pitch_angle"


class PitchStep(Node):
    def __init__(self):
        super().__init__("pitch_step_test")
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
        self.sig = self.create_publisher(LoopSignal, "/sentry/test/loop_signal", QoSProfile(depth=10))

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

    def ready(self):
        return (self.state is not None and self.attitude is not None and
                1 in self.motors and 2 in self.motors and
                is_finite(self.state.pitch) and is_finite(self.state.ref_pitch) and
                is_finite(self.attitude.pitch) and is_finite(self.attitude.pitch_vel))

    def current_row(self):
        if not self.ready():
            return None
        a = self.attitude
        p = self.motors[2]
        values = (self.state.pitch, a.pitch_vel, p.angle, p.raw_current, a.pitch)
        if not all(is_finite(v) for v in values):
            return None
        return [time.monotonic(), float(self.state.pitch), float(a.pitch_vel),
                float(p.angle), float(p.raw_current), bool(self.state.output_active),
                float(a.pitch)]

    def stop_signal(self):
        # Repeat: the tuner watchdog is the final safety net, but a single
        # best-effort publish must not be the only stop request.
        for _ in range(5):
            if not rclpy.ok():
                return
            m = LoopSignal()
            m.header.stamp = self.get_clock().now().to_msg()
            m.loop = LOOP
            m.signal = 0.0
            m.enable = False
            self.sig.publish(m)
            rclpy.spin_once(self, timeout_sec=0.01)

    def run_signal(self, target, seconds, *, rate=50.0, guard_center=None,
                   guard_tol=None, ramp_rate=0.2, start_value=None):
        """Publish a ramped control-coordinate reference.

        Returns ``(rows, aborted)``.  If a guard trips, output is stopped and
        the caller must not start a second phase without an explicit new
        enable decision.
        """
        seconds = require_finite("seconds", seconds, lo=0.0, allow_zero=False)
        rate = require_finite("rate", rate, lo=1.0, hi=500.0)
        target = require_finite("target", target)
        ramp_rate = require_finite("ramp_rate", ramp_rate, lo=0.0)
        if guard_center is not None:
            guard_center = require_finite("guard_center", guard_center)
        if guard_tol is not None:
            guard_tol = require_finite("guard_tol", guard_tol, lo=0.0, allow_zero=False)

        send_target = target
        if guard_center is not None and guard_tol is not None:
            send_target = min(max(target, guard_center - guard_tol),
                              guard_center + guard_tol)
            if abs(send_target - target) > 1e-9:
                print(f"[warn] target limited: {target:+.4f} -> {send_target:+.4f}", flush=True)

        start = start_value if is_finite(start_value) else (self.current_row() or [None, 0.0])[1]
        start = float(start)
        delta = send_target - start
        ramp_sec = abs(delta) / ramp_rate if ramp_rate > 0.0 else 0.0
        ramp_sec = min(ramp_sec, seconds)
        period = 1.0 / rate
        end = time.monotonic() + seconds
        t0 = time.monotonic()
        next_pub = t0
        rows = []
        aborted = False

        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.002)
            now = time.monotonic()
            if now >= next_pub:
                elapsed = now - t0
                if ramp_sec > 0.0:
                    frac = min(1.0, max(0.0, elapsed / ramp_sec))
                    send = start + delta * frac
                else:
                    send = send_target
                m = LoopSignal()
                m.header.stamp = self.get_clock().now().to_msg()
                m.loop = LOOP
                m.signal = float(send)
                m.enable = True
                self.sig.publish(m)
                next_pub = now + period

            row = self.current_row()
            if row is None:
                continue
            rows.append(row)
            if not all(is_finite(v) for v in (row[1], row[2], row[3], row[4], row[6])):
                print("[abort] non-finite telemetry; stopping output", flush=True)
                self.stop_signal()
                aborted = True
                break
            if not row[5]:
                print("[abort] controller output_active=false", flush=True)
                self.stop_signal()
                aborted = True
                break
            if guard_center is not None and guard_tol is not None:
                if abs(row[1] - guard_center) > guard_tol:
                    print(f"[abort] ctrl_pitch={row[1]:+.4f} deviates from "
                          f"{guard_center:+.4f} by more than {guard_tol:.3f} rad",
                          flush=True)
                    self.stop_signal()
                    aborted = True
                    break
        return rows, aborted


def main():
    ap = argparse.ArgumentParser(description="Bounded pitch control-coordinate step test")
    ap.add_argument("--step", type=float, default=0.1, help="control-coordinate reference change [rad]")
    ap.add_argument("--torque", type=float, default=0.5, help="maximum gimbal torque [N*m]")
    ap.add_argument("--pitch-kp", type=float, default=0.237120)
    ap.add_argument("--ramp-rate", type=float, default=0.2, help="reference ramp [rad/s]")
    ap.add_argument("--torque-slew", type=float, default=1.0, help="torque slew limit [N*m/s]")
    # 默认 None = 不改动节点的重力前馈（保留 yaml / 辨识填进去的值）。
    # 之前默认 0.0 会把前馈清零：pitch 要自己攒 0.19 N*m 顶重力 + 0.36 N*m
    # 破静摩擦，阶跃几乎走不动（2026-09-21 实测只走了 0.011/0.10 rad）。
    ap.add_argument("--ff-cos", type=float, default=None, help="pitch 重力前馈 cos 系数（不填=保持现状）")
    ap.add_argument("--ff-sin", type=float, default=None, help="pitch 重力前馈 sin 系数（不填=保持现状）")
    ap.add_argument("--out", default="/tmp/pitch_step_test.csv")
    ap.add_argument("--confirm-bench", action="store_true")
    ap.add_argument("--no-rc", action="store_true")
    args = ap.parse_args()

    if not args.confirm_bench:
        raise SystemExit("refusing to move motors without --confirm-bench")
    require_finite("--step", args.step)
    require_finite("--torque", args.torque, lo=0.0, hi=2.223, allow_zero=False)
    require_finite("--ramp-rate", args.ramp_rate, lo=0.001, hi=5.0)
    require_finite("--torque-slew", args.torque_slew, lo=0.01, hi=20.0)
    require_finite("--pitch-kp", args.pitch_kp, lo=0.0)
    if args.ff_cos is not None:
        require_finite("--ff-cos", args.ff_cos)
    if args.ff_sin is not None:
        require_finite("--ff-sin", args.ff_sin)
    if not (0.02 <= abs(args.step) <= 0.2):
        raise SystemExit("|--step| must be in [0.02, 0.2] rad")

    rclpy.init()
    node = PitchStep()
    snapshot: dict[str, object] = {}
    aborted = False
    try:
        node.wait(lambda: node.rc is not None, 5.0, "remote control")
        node.wait(lambda: node.attitude is not None, 5.0, "attitude")
        node.wait(lambda: 1 in node.motors and 2 in node.motors, 5.0, "gimbal motors")
        # bridge/imu can start before gimbal_controller; never call param set
        # until the controller has actually published state.
        node.wait(lambda: node.state is not None, 15.0, "gimbal controller state")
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
        yaw_mid = require_finite("yaw_mid", node.motors[1].angle)
        set_param("yaw_output_sign", 0.0)
        set_param("pitch_output_sign", 1.0)
        set_param("yaw_mid", yaw_mid)
        set_param("pitch_mid", pitch_mid)
        set_param("max_gimbal_torque", args.torque)
        set_param("yaw_velocity_max_out", args.torque)
        set_param("pitch_velocity_max_out", args.torque)
        set_param("pitch_velocity_kp", args.pitch_kp)
        set_param("yaw_velocity_max_iout", 0.0)
        set_param("pitch_velocity_max_iout", 0.02)
        set_param("yaw_angle_max_out", 13.0)
        set_param("pitch_angle_max_out", 15.0)
        set_param("init_timeout_sec", 3.0)
        set_param("require_arm_cycle", False)
        set_param("max_torque_slew_nm_s", args.torque_slew)
        set_param("aim_max_slew_pitch_rad_s", args.ramp_rate)
        if args.ff_cos is not None:
            set_param("pitch_gravity_ff_cos", args.ff_cos)
        if args.ff_sin is not None:
            set_param("pitch_gravity_ff_sin", args.ff_sin)
        print(">>> 3 s before output enable", flush=True)
        node.spin(3.0)
        set_param("enable_output", True)
        node.wait(lambda: node.state is not None and node.state.output_active, 30.0,
                  "output active")
        node.wait(lambda: node.state is not None and node.state.initialized, 10.0,
                  "gimbal initialized")
        node.spin(0.5)

        baseline_center = require_finite("initial ctrl_pitch", node.state.pitch)
        print(f">>> controller coordinate baseline ctrl_pitch={baseline_center:+.4f} rad", flush=True)
        baseline_rows, base_abort = node.run_signal(
            baseline_center, 1.0, ramp_rate=0.0, start_value=baseline_center)
        baseline_actual = safe_fmean(r[1] for r in baseline_rows)
        if not is_finite(baseline_actual):
            raise RuntimeError("no finite baseline samples")
        if base_abort:
            aborted = True
            step_rows = []
            return_rows = []
        else:
            guard_tol = min(0.5, max(0.1, abs(args.step) * 1.5 + 0.05))
            print(f">>> reference ramp {args.step:+.3f} rad at {args.ramp_rate:.3f} rad/s; "
                  f"guard={guard_tol:.3f} rad", flush=True)
            step_rows, step_abort = node.run_signal(
                baseline_actual + args.step, 3.0, ramp_rate=args.ramp_rate,
                start_value=baseline_actual, guard_center=baseline_actual,
                guard_tol=guard_tol)
            if step_abort:
                aborted = True
                return_rows = []
            else:
                step_now = safe_fmean((r[1] for r in step_rows), baseline_actual + args.step)
                return_rows, return_abort = node.run_signal(
                    baseline_actual, 3.0, ramp_rate=args.ramp_rate,
                    start_value=step_now, guard_center=baseline_actual,
                    guard_tol=guard_tol)
                aborted = aborted or return_abort
        node.stop_signal()
        node.spin(0.3)

        all_rows = baseline_rows + step_rows + return_rows
        with open(args.out, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t_mono", "ctrl_pitch", "imu_pitch_vel_raw", "motor_pitch_angle",
                        "motor_pitch_current_raw", "active", "imu_pitch_raw"])
            w.writerows(all_rows)

        base = safe_fmean(r[1] for r in baseline_rows)
        step_final = safe_fmean(r[1] for r in step_rows)
        return_final = safe_fmean(r[1] for r in return_rows)
        if step_rows:
            if args.step > 0:
                extreme = safe_max(r[1] for r in step_rows)
                overshoot = extreme - base - args.step
            else:
                extreme = safe_min(r[1] for r in step_rows)
                overshoot = base + args.step - extreme
            reached = step_final - base
        else:
            extreme = overshoot = reached = float("nan")
        max_speed = safe_max_abs(r[2] for r in all_rows)
        transitions = summarize_sign_changes(r[2] for r in all_rows)
        max_current = safe_max_abs(r[4] for r in all_rows)
        print(f"[result] base={base:+.4f} step_final={step_final:+.4f} "
              f"return_final={return_final:+.4f}", flush=True)
        print(f"[result] reached={reached:+.4f} overshoot={overshoot:+.4f} rad", flush=True)
        print(f"[result] max_speed={max_speed:.4f} sign_changes={transitions} "
              f"max_current={max_current:.0f}", flush=True)
        reached_ok = (is_finite(reached) and
                      reached * (1.0 if args.step > 0 else -1.0) >= 0.6 * abs(args.step))
        overshoot_ok = is_finite(overshoot) and overshoot <= 0.5 * abs(args.step)
        return_ok = is_finite(return_final) and abs(return_final - base) <= 0.05
        stable = is_finite(max_speed) and transitions <= 8 and max_speed <= 1.0
        print(f"[verdict] reached_ok={reached_ok} overshoot_ok={overshoot_ok} "
              f"return_ok={return_ok} stable={stable} aborted={aborted}", flush=True)
        print(f"[csv] {args.out}", flush=True)
        return 2 if aborted else 0
    finally:
        try:
            node.stop_signal()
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
