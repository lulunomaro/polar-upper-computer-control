#!/usr/bin/env python3
"""yaw 手动档验证（假遥控器）：发布 RemoteControl 模拟 SC 中档 + 推 yaw 摇杆。

不需要真遥控器（电池没电也能测）。验证：
  * SC 中档(s[0]=3) -> MODE_IMU（遥控器手动）
  * +ch[0] -> 参照系 yaw 反向（原 C: reference.yaw -= deadline(ch[0])/SENSITIVITY）
  * 转速 = ch[0]/rc_sensitivity(100000) 每 ms  -> ch[0]=100 时约 1 rad/s
  * rc_deadband 生效（|ch[0]|<=20 不动）
"""
import argparse
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sentry_msgs.msg import GimbalState, RemoteControl

from sentry_tuner.bench_common import restore_safe_params, set_param


class FakeRc(Node):
    def __init__(self):
        super().__init__("yaw_rc_test")
        self.s = None
        self.create_subscription(GimbalState, "/sentry/gimbal/state",
                                 lambda m: setattr(self, "s", m), qos_profile_sensor_data)
        self.pub = self.create_publisher(RemoteControl, "/sentry/remote_control",
                                         QoSProfile(depth=10))

    def send(self, ch0, sc=3, online=True):
        m = RemoteControl()
        m.online = online
        m.ch = [int(ch0), 0, 0, 0]
        m.s = [int(sc), 3]
        self.pub.publish(m)

    def spin(self, seconds, ch0=0.0, sc=3):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            self.send(ch0, sc)
            rclpy.spin_once(self, timeout_sec=0.005)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stick", type=float, default=100.0, help="ch[0] 推杆量（原车满量程 660）")
    ap.add_argument("--duration", type=float, default=0.8)
    ap.add_argument("--torque", type=float, default=1.0)
    ap.add_argument("--confirm-bench", action="store_true")
    args = ap.parse_args()
    if not args.confirm_bench:
        raise SystemExit("refusing to move motors without --confirm-bench")

    rclpy.init()
    n = FakeRc()
    t0 = time.monotonic()
    while n.s is None:
        rclpy.spin_once(n, timeout_sec=0.01)
        if time.monotonic() - t0 > 30:
            raise SystemExit("timeout waiting gimbal state")
    enabled = False
    try:
        # 台架：旁路真遥控器（它没电），用 bench_sw_sc 模拟 SC 中档
        set_param("bench_no_rc", True)
        set_param("bench_sw_sc", 3)
        set_param("max_gimbal_torque", args.torque)
        set_param("yaw_velocity_max_out", args.torque)
        set_param("enable_output", True)
        enabled = True
        # 1) 模拟中档 + 摇杆回中（应先进入 MODE_IMU 且不动）
        n.spin(1.0, 0.0, 3)
        print(f">>> SC 中档、摇杆回中: mode={n.s.mode} yaw={n.s.yaw:+.4f}", flush=True)
        dead0 = float(n.s.yaw)
        n.spin(0.5, 10.0, 3)          # 死区内（<=20）
        print(f"[result] 死区内(10) Δyaw={float(n.s.yaw) - dead0:+.4f} rad（应≈0）", flush=True)
        # 2) 推杆 +100 -> 期望约 -1 rad/s
        y0 = float(n.s.yaw)
        t = time.monotonic()
        n.spin(args.duration, args.stick, 3)
        dt = time.monotonic() - t
        dy = float(n.s.yaw) - y0
        rate = dy / dt if dt > 0 else float("nan")
        expect = -args.stick / 100000.0 * 1000.0   # rad/s（per-ms 归一化）
        print(f"[result] 推杆 +{args.stick:.0f} {dt:.2f}s: Δyaw={dy:+.4f} rad  平均速率={rate:+.3f} rad/s", flush=True)
        print(f"[result] 理论速率={expect:+.3f} rad/s（原 C 约定：+ch[0] -> yaw 反向）", flush=True)
        # 3) 松杆应停住
        y1 = float(n.s.yaw)
        n.spin(1.0, 0.0, 3)
        print(f"[result] 松杆后 drift={float(n.s.yaw) - y1:+.4f} rad（应≈0）", flush=True)
        dir_ok = (dy < -0.05) if args.stick > 0 else (dy > 0.05)
        rate_ok = abs(rate - expect) < 0.5 * abs(expect) + 0.15
        print(f"[verdict] rc_yaw_direction_ok={dir_ok} rc_yaw_rate_ok={rate_ok}", flush=True)
    finally:
        if enabled:
            try:
                set_param("enable_output", False)
            except Exception:
                pass
        try:
            restore_safe_params()
        except Exception:
            pass
        for _ in range(6):
            n.send(0.0, 2, False)     # 最后发安全档+掉线（避免残留）
            n.spin(0.05)
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
