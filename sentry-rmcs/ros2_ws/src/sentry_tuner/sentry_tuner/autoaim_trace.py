#!/usr/bin/env python3
"""持续录制器：100Hz 记录云台状态 + 自瞄输出，只保留最近 ~120 秒。

用途：甩头是亚秒级事件，1Hz 的桥日志抓不到。这里常驻运行，
用户复现后直接看最后 20 秒即可定位。
"""
import csv, math, os, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sentry_msgs.msg import GimbalState
from std_msgs.msg import Float64MultiArray

OUT = "/tmp/aa_trace.csv"
KEEP_SEC = 120.0
FIELDS = ["t", "yaw", "pitch", "yaw_vel", "ref_yaw", "ref_pitch", "aim_mode", "mode",
          "out_active", "err", "dx", "dy", "dz", "ctrl", "ff_yaw"]


class Trace(Node):
    def __init__(self):
        super().__init__("aa_trace")
        self.state = None
        self.out = None
        self.ff = None
        self.rows = []
        self.create_subscription(GimbalState, "/sentry/gimbal/state",
                                 lambda m: setattr(self, "state", m), qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, "/sentry/autoaim_out",
                                 lambda m: setattr(self, "out", m.data),
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Float64MultiArray, "/sentry/aim_ff",
                                 lambda m: setattr(self, "ff", m.data),
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(0.01, self.tick)
        self.last_flush = 0.0

    def tick(self):
        s = self.state
        if s is None:
            return
        now = time.monotonic()
        d = self.out if self.out and len(self.out) >= 5 else [float("nan")] * 5
        ff = self.ff[0] if self.ff else 0.0
        try:
            err = math.atan2(math.sin(float(s.ref_yaw) - float(s.yaw)),
                             math.cos(float(s.ref_yaw) - float(s.yaw)))
        except ValueError:
            err = float("nan")
        self.rows.append([round(now, 3), round(float(s.yaw), 4), round(float(s.pitch), 4),
                          round(float(s.yaw_velocity), 4), round(float(s.ref_yaw), 4),
                          round(float(s.ref_pitch), 4), int(s.aim_mode), int(s.mode),
                          1 if s.output_active else 0, round(err, 4),
                          round(float(d[0]), 4), round(float(d[1]), 4), round(float(d[2]), 4),
                          round(float(d[3]), 2), round(float(ff), 4)])
        if now - self.last_flush > 2.0:
            self.last_flush = now
            cutoff = now - KEEP_SEC
            self.rows = [r for r in self.rows if r[0] >= cutoff]
            tmp = OUT + ".tmp"
            with open(tmp, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(FIELDS)
                w.writerows(self.rows)
            os.replace(tmp, OUT)


def main():
    rclpy.init()
    n = Trace()
    while rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.01)


if __name__ == "__main__":
    main()