#!/usr/bin/env python3
"""Pitch gravity feedforward identification (slow control-coordinate ramp).

Safety and coordinate notes
---------------------------
* ``ctrl_pitch`` is ``GimbalState.pitch`` in controller coordinates
  (raw IMU pitch minus the INIT-latched zero).  ``imu_pitch_raw`` is recorded
  separately and is never compared with the reference.
* The reference ramp rate is applied both by the script's target profile and
  by ``aim_max_slew_pitch_rad_s``; torque is slew-limited via
  ``max_torque_slew_nm_s``.
* A guard aborts on non-finite telemetry, excessive velocity, excessive
  tracking error, torque saturation/stall, or controller output being disabled.
* The return phase is skipped after an abort: a guard must never immediately
  re-enable torque for a "return" move.
"""
import argparse
import csv
import math
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sentry_msgs.msg import (Attitude, DjiMotorStateArray, GimbalState,
                             LoopSignal, RemoteControl)

try:
    from sentry_tuner.bench_common import (
        CTRL, TORQUE_PER_RAW, get_param, is_finite, require_finite,
        restore_params, restore_safe_params, snapshot_params, set_param, wait_for,
    )
except ImportError:
    from bench_common import (  # type: ignore
        CTRL, TORQUE_PER_RAW, get_param, is_finite, require_finite,
        restore_params, restore_safe_params, snapshot_params, set_param, wait_for,
    )

LOOP = "gimbal_pitch_angle"


class PitchGravityId(Node):
    def __init__(self):
        super().__init__("pitch_gravity_id")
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

    def row(self):
        if self.state is None or self.attitude is None or 2 not in self.motors:
            return None
        p = self.motors[2]
        values = (self.state.pitch, self.state.ref_pitch, self.attitude.pitch,
                  self.attitude.pitch_vel, p.angle, p.raw_current)
        if not all(is_finite(v) for v in values):
            return None
        return [time.monotonic(), float(self.state.pitch), float(self.state.ref_pitch),
                float(self.attitude.pitch), float(self.attitude.pitch_vel),
                float(p.angle), float(p.raw_current),
                float(p.raw_current) * TORQUE_PER_RAW, bool(self.state.output_active)]

    def stop_signal(self):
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

    def hold(self, value, seconds, *, rate=50.0, guard=None):
        """Hold/ramp one absolute control-coordinate reference.

        Returns ``(rows, aborted)``.  On any abort the injection is disabled
        and the caller must not issue another motion without a fresh decision.
        """
        value = require_finite("hold value", value)
        seconds = require_finite("hold seconds", seconds, lo=0.0, allow_zero=False)
        rate = require_finite("hold rate", rate, lo=1.0, hi=500.0)
        end = time.monotonic() + seconds
        period = 1.0 / rate
        next_pub = time.monotonic()
        rows = []
        aborted = False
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
            if r is None:
                continue
            rows.append(r)
            if not all(is_finite(v) for v in r[1:8]):
                print("[abort] non-finite telemetry; stopping output", flush=True)
                aborted = True
            elif not r[8]:
                print("[abort] controller output_active became false", flush=True)
                aborted = True
            elif guard is not None and guard(r):
                aborted = True
            if aborted:
                self.stop_signal()
                break
        return rows, aborted


def fit(pts):
    """Least-squares fit tau = a*cos(theta) + b*sin(theta) without numpy."""
    clean = [(float(th), float(tau)) for th, tau in pts
             if is_finite(th) and is_finite(tau)]
    if len(clean) < 3:
        return None
    scc = scs = sss = syc = sys_ = 0.0
    for th, tau in clean:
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
    if not (is_finite(a) and is_finite(b)):
        return None
    return a, b


def main():
    ap = argparse.ArgumentParser(description="Pitch gravity feedforward identification")
    ap.add_argument("--span", type=float, default=-0.40, help="control-coordinate travel; negative = up")
    ap.add_argument("--ramp-rate", type=float, default=0.02, help="reference ramp [rad/s]")
    ap.add_argument("--max-torque", type=float, default=1.0)
    ap.add_argument("--torque-slew", type=float, default=1.0, help="torque slew [N*m/s]")
    ap.add_argument("--abort-vel", type=float, default=0.30, help="raw pitch velocity guard [rad/s]")
    ap.add_argument("--stall-sec", type=float, default=4.0, help="abort after this long at torque limit")
    ap.add_argument("--max-tracking-error", type=float, default=0.30,
                    help="abort if |ref_pitch-ctrl_pitch| exceeds this [rad]")
    ap.add_argument("--max-current", type=float, default=28000.0, help="raw current guard")
    ap.add_argument("--ff-cos", type=float, default=0.0, help="fallback gravity FF cos restore if snapshot fails")
    ap.add_argument("--ff-sin", type=float, default=0.0, help="fallback gravity FF sin restore if snapshot fails")
    ap.add_argument("--out", default="/tmp/pitch_gravity_id.csv")
    ap.add_argument("--confirm-bench", action="store_true")
    ap.add_argument("--no-rc", action="store_true")
    args = ap.parse_args()

    if not args.confirm_bench:
        raise SystemExit("refusing to move motors without --confirm-bench")
    require_finite("--span", args.span)
    require_finite("--ramp-rate", args.ramp_rate, lo=0.001, hi=0.5)
    require_finite("--max-torque", args.max_torque, lo=0.0, hi=2.223, allow_zero=False)
    require_finite("--torque-slew", args.torque_slew, lo=0.01, hi=20.0)
    require_finite("--abort-vel", args.abort_vel, lo=0.01, hi=5.0)
    require_finite("--stall-sec", args.stall_sec, lo=0.5, hi=30.0)
    require_finite("--max-tracking-error", args.max_tracking_error, lo=0.02, hi=1.0)
    require_finite("--max-current", args.max_current, lo=1.0, hi=30000.0)
    require_finite("--ff-cos", args.ff_cos)
    require_finite("--ff-sin", args.ff_sin)
    if not (0.02 <= abs(args.span) <= 0.6):
        raise SystemExit("|--span| must be in [0.02, 0.6] rad")

    rclpy.init()
    node = PitchGravityId()
    snapshot: dict[str, object] = {}
    aborted = False
    try:
        node.wait(lambda: node.rc is not None, 5.0, "remote control")
        node.wait(lambda: node.attitude is not None, 5.0, "attitude")
        node.wait(lambda: 1 in node.motors and 2 in node.motors, 5.0, "gimbal motors")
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

        yaw_mid = require_finite("yaw_mid", node.motors[1].angle)
        pitch_mid = require_finite("pitch_mid", node.motors[2].angle)
        set_param("yaw_output_sign", 0.0)
        set_param("pitch_output_sign", 1.0)
        set_param("yaw_mid", yaw_mid)
        set_param("pitch_mid", pitch_mid)
        set_param("max_gimbal_torque", args.max_torque)
        set_param("pitch_velocity_max_out", args.max_torque)
        set_param("pitch_velocity_max_iout", 0.0)
        set_param("pitch_angle_max_out", 15.0)
        set_param("max_torque_slew_nm_s", args.torque_slew)
        set_param("aim_max_slew_pitch_rad_s", abs(args.ramp_rate))
        set_param("init_timeout_sec", 3.0)
        set_param("pitch_gravity_ff_cos", 0.0)
        set_param("pitch_gravity_ff_sin", 0.0)
        set_param("require_arm_cycle", False)
        print(">>> 3 s before output enable", flush=True)
        node.spin(3.0)
        set_param("enable_output", True)
        node.wait(lambda: node.state is not None and node.state.output_active, 30.0,
                  "output active")
        node.wait(lambda: node.state is not None and node.state.initialized, 10.0,
                  "gimbal initialized")
        node.spin(0.5)

        base = require_finite("base ctrl_pitch", node.state.pitch)
        target = base + args.span
        upper = get_param("pitch_upper_limit")
        lower = get_param("pitch_lower_limit")
        if is_finite(upper) and is_finite(lower):
            clamped = min(max(target, float(lower)), float(upper))
            if abs(clamped - target) > 1e-9:
                print(f"[warn] span target {target:+.4f} clamped to controller limit "
                      f"{clamped:+.4f} [{float(lower):+.3f}, {float(upper):+.3f}]", flush=True)
            target = clamped
        seconds = abs(target - base) / abs(args.ramp_rate) + 1.0
        print(f">>> ctrl_pitch={base:+.4f} -> {target:+.4f} rad, ramp={args.ramp_rate:.3f} rad/s, "
              f"torque<={args.max_torque:.2f} N*m, slew<={args.torque_slew:.2f} N*m/s", flush=True)

        stall = {"t": None}
        def guard(r):
            if not all(is_finite(v) for v in r[1:8]):
                print("!! non-finite telemetry", flush=True)
                return True
            if abs(r[4]) > args.abort_vel:
                print(f"!! pitch velocity {r[4]:+.3f} rad/s over guard", flush=True)
                return True
            if abs(r[2] - r[1]) > args.max_tracking_error:
                print(f"!! tracking error {r[2] - r[1]:+.3f} rad over guard", flush=True)
                return True
            if abs(r[1] - base) > abs(args.span) + 0.15:
                print(f"!! travel {r[1] - base:+.3f} rad over guard", flush=True)
                return True
            if abs(r[6]) > args.max_current:
                print(f"!! raw current {r[6]:+.0f} over guard", flush=True)
                return True
            if abs(r[7]) > 0.97 * args.max_torque:
                if stall["t"] is None:
                    stall["t"] = r[0]
                    print("!! torque at limit; observing stall window", flush=True)
                elif r[0] - stall["t"] > args.stall_sec:
                    print(f"!! torque at limit for {args.stall_sec:.1f} s; aborting", flush=True)
                    return True
            else:
                stall["t"] = None
            return False

        baseline_rows, baseline_abort = node.hold(base, 2.0, guard=guard)
        aborted = baseline_abort
        up_rows, down_rows = [], []
        if not aborted:
            stall["t"] = None
            up_rows, up_abort = node.hold(target, seconds, guard=guard)
            aborted = up_abort
            if not aborted:
                stall["t"] = None
                down_rows, down_abort = node.hold(base, seconds, guard=guard)
                aborted = down_abort
        node.stop_signal()
        node.spin(0.3)

        all_rows = baseline_rows + up_rows + down_rows
        with open(args.out, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t_mono", "ctrl_pitch", "ref_pitch", "imu_pitch_raw",
                        "imu_pitch_vel_raw", "motor_pitch_angle",
                        "motor_pitch_current_raw", "motor_pitch_torque_nm_est", "active"])
            w.writerows(all_rows)

        bins = {}
        for r in all_rows:
            if abs(r[4]) > 0.05 or not is_finite(r[1]) or not is_finite(r[7]):
                continue
            key = round(r[1] / 0.05) * 0.05
            bins.setdefault(key, []).append(r[7])
        pts = []
        for key, vals in sorted(bins.items()):
            clean = [v for v in vals if is_finite(v)]
            if len(clean) >= 5:
                pts.append((key, statistics.median(clean)))
        print("[result] ctrl_pitch -> quasi-static torque (negative = upward support)")
        for th, tau in pts:
            print(f"    ctrl_pitch={th:+.3f} rad  tau={tau:+.4f} N*m  (n={len(bins[round(th / 0.05) * 0.05])})")
        result = fit(pts)
        if result:
            a, b = result
            print(f"[result] fit tau_g(theta) = {a:+.4f}*cos(theta) + {b:+.4f}*sin(theta)")
            print(f"[result] set pitch_gravity_ff_cos={a:.4f} pitch_gravity_ff_sin={b:.4f}")
        else:
            print("[result] not enough finite quasi-static bins for a fit")
        print(f"[verdict] aborted={aborted}")
        print(f"[csv] {args.out}", flush=True)
        return 2 if aborted else 0
    finally:
        try:
            node.stop_signal()
        except Exception:
            pass
        try:
            set_param("enable_output", False)
        except Exception:
            pass
        if "pitch_gravity_ff_cos" not in snapshot:
            try:
                set_param("pitch_gravity_ff_cos", args.ff_cos)
            except Exception:
                pass
        if "pitch_gravity_ff_sin" not in snapshot:
            try:
                set_param("pitch_gravity_ff_sin", args.ff_sin)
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
