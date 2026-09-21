#!/usr/bin/env python3
"""哨兵自瞄桥（我们这侧）：RMCS 自瞄 <-> /sentry/command

1) /sentry/attitude  ->  /sentry/imu_raw  [qx,qy,qz,qw,gx,gy,gz]
   （喂给 RMCS 自瞄的 ImuSnapshot，姿态约定要与它的 OdomImu 对齐；
     用 --yaw-offset/--pitch-offset/--roll-offset 和 --axis-map 现场标定）
2) /sentry/autoaim_out [dx,dy,dz,control,shoot] -> /sentry/command (SentryCommand)
   yaw   = atan2(dy,dx)*yaw-sign + yaw-offset
   pitch = -atan2(dz,hypot(dx,dy))*pitch-sign + pitch-offset   （我们：正 pitch = 低头）
   并做安全处理：control=False -> tracking=False（让云台回搜索）；数值非有限 -> 不发
"""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sentry_msgs.msg import Attitude, SentryCommand
from std_msgs.msg import Float64MultiArray


def euler_to_quat(yaw, pitch, roll):
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    return (sr * cp * cy - cr * sp * sy,   # x
            cr * sp * cy + sr * cp * sy,   # y
            cr * cp * sy - sr * sp * cy,   # z
            cr * cp * cy + sr * sp * sy)   # w


class Bridge(Node):
    def __init__(self, args):
        super().__init__("autoaim_bridge")
        self.a = args
        self.last_cmd = None
        self.last_cmd_t = 0.0
        self.create_subscription(Attitude, "/sentry/attitude", self.on_att, qos_profile_sensor_data)
        # ⚠️ 适配组件用 best_effort 发；RELIABLE 订阅会静默收不到
        self.create_subscription(Float64MultiArray, "/sentry/autoaim_out", self.on_cmd,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.imu_pub = self.create_publisher(Float64MultiArray, "/sentry/imu_raw",
                                             QoSProfile(depth=10))
        # best_effort 发布对 RELIABLE/BEST_EFFORT 订阅都兼容
        self.cmd_pub = self.create_publisher(SentryCommand, "/sentry/command",
                                             QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.log_t = 0.0
        self.get_logger().info(
            f"autoaim_bridge 就绪: yaw_sign={args.yaw_sign} yaw_offset={args.yaw_offset} "
            f"pitch_sign={args.pitch_sign} pitch_offset={args.pitch_offset}")

    def on_att(self, m):
        qx, qy, qz, qw = euler_to_quat(m.yaw, m.pitch, m.roll)
        out = Float64MultiArray()
        out.data = [qx, qy, qz, qw, m.gyro[2], m.gyro[1], m.gyro[0]]
        self.imu_pub.publish(out)

    def on_cmd(self, m):
        if len(m.data) < 5:
            return
        dx, dy, dz, control, shoot = m.data[:5]
        if not all(math.isfinite(v) for v in (dx, dy, dz, control, shoot)):
            return
        horiz = math.hypot(dx, dy)
        yaw = math.atan2(dy, dx) * self.a.yaw_sign + self.a.yaw_offset
        pitch = -math.atan2(dz, horiz) * self.a.pitch_sign + self.a.pitch_offset
        self.last_cmd = (yaw, pitch, control, shoot, dx, dy, dz)
        self.last_cmd_t = time.monotonic()
        if not control:      # 未锁定 -> 明确让云台进搜索（不要顶旧目标）
            self.send(yaw, pitch, tracking=False, fire=0)
            return
        self.send(yaw, pitch, tracking=True, fire=(2 if shoot > 0.5 else 0))

    def send(self, yaw, pitch, tracking, fire):
        c = SentryCommand()
        c.header.stamp = self.get_clock().now().to_msg()
        c.gimbal_yaw = float(yaw)
        c.gimbal_pitch = float(pitch)
        c.gimbal_valid = True
        c.tracking = bool(tracking)
        c.fire = int(fire)
        c.fric_on = False
        c.take_over = False
        self.cmd_pub.publish(c)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--yaw-sign", type=float, default=1.0)
    ap.add_argument("--yaw-offset", type=float, default=0.0)
    ap.add_argument("--pitch-sign", type=float, default=1.0)
    ap.add_argument("--pitch-offset", type=float, default=0.0)
    args = ap.parse_args()
    rclpy.init()
    n = Bridge(args)
    last_log = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.01)
            now = time.monotonic()
            if now - last_log > 1.0:
                last_log = now
                if n.last_cmd:
                    y, p, c, s, dx, dy, dz = n.last_cmd
                    n.get_logger().info(
                        f"[autoaim] dir=({dx:+.3f},{dy:+.3f},{dz:+.3f}) control={int(c)} shoot={int(s)}"
                        f" -> yaw={y:+.3f} pitch={p:+.3f} rad")
                else:
                    n.get_logger().info("[autoaim] 还没收到 /sentry/autoaim_out")
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
