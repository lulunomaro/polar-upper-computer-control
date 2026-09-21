#!/usr/bin/env python3
"""yaw 符号标定（零输出）：手转 yaw，比较控制坐标 yaw 的变化方向 vs yaw_velocity 符号。

enable_output 全程保持 false（yaml 默认）——不会有任何力矩输出，纯读数据。
判据：手转时 d(ctrl_yaw)/dt 与 state.yaw_velocity 必须同号；
反号 => 速度环正反馈（yaw 跑飞/不收敛的根因）。
"""
import argparse
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sentry_msgs.msg import Attitude, DjiMotorStateArray, GimbalState


class Probe(Node):
    def __init__(self):
        super().__init__("yaw_sign_probe")
        self.s = self.a = None
        self.m = {}
        self.create_subscription(GimbalState, "/sentry/gimbal/state",
                                 lambda x: setattr(self, "s", x), qos_profile_sensor_data)
        self.create_subscription(Attitude, "/sentry/attitude",
                                 lambda x: setattr(self, "a", x), qos_profile_sensor_data)
        self.create_subscription(DjiMotorStateArray, "/sentry/motors",
                                 self.on_m, qos_profile_sensor_data)

    def on_m(self, msg):
        for x in msg.motors:
            if x.can_bus == 2 and x.motor_type == 2 and x.motor_id in (1, 2):
                self.m[x.motor_id] = x


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration", type=float, default=45.0)
    args = ap.parse_args()
    rclpy.init()
    n = Probe()
    end = time.monotonic() + args.duration
    rows = []
    nextp = 0.0
    print(">>> 零输出符号标定中：请慢慢转 yaw（一个方向约 1 秒 → 停 → 转回来），重复几次", flush=True)
    while rclpy.ok() and time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.01)
        if n.s is None or n.a is None or 1 not in n.m:
            continue
        t = time.monotonic()
        rows.append((t, float(n.s.yaw), float(n.s.yaw_velocity), float(n.a.yaw),
                     float(n.a.yaw_vel), float(n.m[1].angle), float(n.m[1].raw_current)))
        if t >= nextp:
            nextp = t + 1.0
            print(f"  ctrl_yaw={n.s.yaw:+.4f} vel={n.s.yaw_velocity:+.4f} | "
                  f"imu_yaw={n.a.yaw:+.4f} gyro_z={n.a.yaw_vel:+.4f} | "
                  f"yaw_motor={n.m[1].angle:+.4f} | pitch_motor={(n.m[2].angle if 2 in n.m else 0):+.4f} I={n.m[1].raw_current:+.0f}", flush=True)
    pairs, mpairs = [], []
    for r0, r1 in zip(rows, rows[1:]):
        dt = r1[0] - r0[0]
        if dt <= 1e-4:
            continue
        dy = (r1[1] - r0[1]) / dt
        dm = (r1[5] - r0[5]) / dt
        if abs(dy) > 0.05:
            pairs.append((dy, r1[2]))
        if abs(dy) > 0.05 and abs(dm) > 0.05:
            mpairs.append((dy, dm))
    if pairs:
        same = sum(1 for dy, v in pairs if (dy > 0) == (v > 0))
        print(f"[result] d(ctrl_yaw)/dt 与 yaw_velocity: 同号 {same} / 反号 {len(pairs) - same}", flush=True)
        print(f"[verdict] yaw_velocity_sign_ok={same > len(pairs) - same}", flush=True)
    else:
        print("[result] 没检测到明显转动（幅度太小或没转）", flush=True)
    if mpairs:
        msame = sum(1 for dy, dm in mpairs if (dy > 0) == (dm > 0))
        print(f"[result] d(ctrl_yaw)/dt 与 d(motor_yaw)/dt: 同号 {msame} / 反号 {len(mpairs) - msame}", flush=True)
        print(f"[verdict] motor_vs_ctrl_sign_ok={msame > len(mpairs) - msame}", flush=True)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
