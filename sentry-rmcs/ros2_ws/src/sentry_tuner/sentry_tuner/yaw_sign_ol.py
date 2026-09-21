#!/usr/bin/env python3
"""yaw 开环力矩方向验证（**不启动云台控制节点**，直接发 MotorCommandArray）。

目的：验证 "+力矩是否让 yaw 正向转"。这是 yaw 环最后一块没验证的环节
（IMU 位置/速度、编码器都已手转标定自洽）。若为负 -> yaw 环是正反馈，跑飞。

用法（容器内，enabled=bridge,imu）：
  python3 yaw_sign_ol.py --torque 0.3 --duration 0.4 --confirm-bench
"""
import argparse
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sentry_msgs.msg import Attitude, DjiMotorStateArray, GimbalState, MotorCommand, MotorCommandArray


class OL(Node):
    def __init__(self):
        super().__init__("yaw_sign_ol")
        self.a = None
        self.m = {}
        self.gimbal_state_seen = False
        self.create_subscription(Attitude, "/sentry/attitude", lambda x: setattr(self, "a", x),
                                 qos_profile_sensor_data)
        self.create_subscription(DjiMotorStateArray, "/sentry/motors", self.on_m,
                                 qos_profile_sensor_data)
        self.create_subscription(GimbalState, "/sentry/gimbal/state",
                                 lambda x: setattr(self, "gimbal_state_seen", True),
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(MotorCommandArray, "/sentry/gimbal/motor_commands",
                                         QoSProfile(depth=10))

    def on_m(self, msg):
        for x in msg.motors:
            if x.can_bus == 2 and x.motor_type == 2 and x.motor_id in (1, 2):
                self.m[x.motor_id] = x

    def send(self, torque, yaw_only=True):
        msg = MotorCommandArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        for mid, tau in ((1, torque), (2, 0.0 if yaw_only else torque)):
            c = MotorCommand()
            c.can_bus = 2
            c.motor_type = 2          # TYPE_M6020
            c.motor_id = mid
            c.control_torque = float(tau)
            msg.commands.append(c)
        self.pub.publish(msg)

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.005)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--torque", type=float, default=0.3)
    ap.add_argument("--duration", type=float, default=0.4)
    ap.add_argument("--baseline", type=float, default=1.0)
    ap.add_argument("--confirm-bench", action="store_true")
    args = ap.parse_args()
    if not args.confirm_bench:
        raise SystemExit("refusing to move motors without --confirm-bench")
    if not (0.05 <= args.torque <= 1.0):
        raise SystemExit("torque must be in [0.05, 1.0] N*m")

    rclpy.init()
    n = OL()
    t0 = time.monotonic()
    while n.a is None or 1 not in n.m:
        rclpy.spin_once(n, timeout_sec=0.01)
        if time.monotonic() - t0 > 20:
            raise SystemExit("timeout waiting for attitude/motors")
    n.spin(0.3)
    if n.gimbal_state_seen:
        raise SystemExit("检测到 /sentry/gimbal/state 发布者：云台控制节点在跑，会与开环抢指令 —— "
                         "请只用 bridge,imu 启动")
    yaw0, mot0 = float(n.a.yaw), float(n.m[1].angle)
    print(f">>> 开环 +{args.torque:.2f} N*m / {args.duration:.2f}s（yaw）基线 yaw={yaw0:+.4f} motor={mot0:+.4f}",
          flush=True)
    try:
        n.spin(args.baseline)
        yaw0, mot0 = float(n.a.yaw), float(n.m[1].angle)
        t0 = time.monotonic()
        vmax = 0.0
        while time.monotonic() - t0 < args.duration:
            n.send(args.torque)
            rclpy.spin_once(n, timeout_sec=0.005)
            if n.a is not None:
                v = float(n.a.yaw_vel)
                if abs(v) > abs(vmax):
                    vmax = v
        n.send(0.0)
        n.spin(1.0)
        yaw1, mot1 = float(n.a.yaw), float(n.m[1].angle)
        dy, dm = yaw1 - yaw0, mot1 - mot0
        print(f"[result] dyaw={dy:+.4f} rad  dmotor={dm:+.4f} rad  peak_vyaw={vmax:+.3f} rad/s", flush=True)
        ok = dy > 0.002 and dm > 0.002
        print(f"[verdict] torque_positive_drives_yaw_positive={ok}", flush=True)
        if not ok and dy < -0.002:
            print("[verdict] => yaw 力矩方向为负：yaw 环是正反馈，需把该电机 reversed 置 true（角度/速度/力矩一起翻）",
                  flush=True)
    finally:
        for _ in range(10):
            try:
                n.send(0.0)
                n.spin(0.05)
            except Exception:
                break
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
