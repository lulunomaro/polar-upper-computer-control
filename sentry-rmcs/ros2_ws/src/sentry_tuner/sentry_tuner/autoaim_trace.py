#!/usr/bin/env python3
"""持续录制器：100Hz 记录云台状态 + 自瞄输出，只保留最近 ~120 秒。

用途：甩头是亚秒级事件，1Hz 的桥日志抓不到。这里常驻运行，
用户复现后直接看最后 20 秒即可定位。
"""
import csv, math, os, time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sentry_msgs.msg import Attitude, GimbalState, SentryCommand
from std_msgs.msg import Float64MultiArray

OUT = os.environ.get("SENTRY_TRACE_PATH", "/tmp/aa_trace.csv")
KEEP_SEC = 120.0
FIELDS = ["t", "yaw", "pitch", "yaw_vel", "ref_yaw", "ref_pitch", "aim_mode", "mode",
          "out_active", "err", "dx", "dy", "dz", "ctrl", "ff_yaw",
          "cmd_yaw", "cmd_pitch", "cmd_tracking", "cmd_age", "out_age", "state_age",
          "ros_time_ns", "cmd_header_age", "state_header_age", "sample_dt",
          "imu_yaw", "imu_pitch", "imu_roll", "gyro_x", "gyro_y", "gyro_z",
          "imu_board_stamp", "imu_header_age", "imu_age", "bridge_state",
          "bridge_requested_yaw", "bridge_requested_pitch", "bridge_source_ctrl",
          "bridge_diagnostic_age"]


def header_age(message, ros_now_ns):
    """Seconds since the publisher's ROS stamp, not camera exposure time.

    Subtract integer nanoseconds before converting to seconds. A missing/zero
    stamp is unknown; a negative age is retained to expose clock disagreement.
    This is comparable only when publishers and recorder share a ROS clock.
    """
    stamp = getattr(getattr(message, "header", None), "stamp", None)
    if stamp is None:
        return float("nan")
    stamp_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    if stamp_ns == 0:
        return float("nan")
    return (ros_now_ns - stamp_ns) / 1_000_000_000


def write_snapshot(path, rows):
    """Write an immutable snapshot without blocking ROS callbacks.

    Yield between small CSV batches so formatting thousands of floats cannot
    monopolize the GIL. There is only one writer; readers see an atomic replace.
    """
    tmp = path + ".tmp"
    with open(tmp, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(FIELDS)
        for start in range(0, len(rows), 64):
            writer.writerows(rows[start:start + 64])
            time.sleep(0)
    os.replace(tmp, path)


class Trace(Node):
    def __init__(self):
        super().__init__("aa_trace")
        self.state = None
        self.out = None
        self.ff = None
        self.command = None
        self.imu = None
        self.diagnostic = None
        self.received_at = {}
        self.rows = deque()
        self.last_sample = None
        self.writer = ThreadPoolExecutor(max_workers=1, thread_name_prefix="trace_csv")
        self.pending_write = None
        self.create_subscription(GimbalState, "/sentry/gimbal/state",
                                 lambda m: self.receive("state", m), qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, "/sentry/autoaim_out",
                                 lambda m: self.receive("out", m.data),
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Float64MultiArray, "/sentry/aim_ff",
                                 lambda m: setattr(self, "ff", m.data),
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(SentryCommand, "/sentry/command",
                                 lambda m: self.receive("command", m), qos_profile_sensor_data)
        self.create_subscription(Attitude, "/sentry/attitude",
                                 lambda m: self.receive("imu", m), qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, "/sentry/autoaim_bridge_diagnostics",
                                 lambda m: self.receive("diagnostic", m.data),
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(0.01, self.tick)
        self.last_flush = 0.0

    def receive(self, name, value):
        setattr(self, name, value)
        self.received_at[name] = time.monotonic()

    def tick(self):
        s = self.state
        if s is None:
            return
        now = time.monotonic()
        ros_now_ns = self.get_clock().now().nanoseconds
        sample_dt = now - self.last_sample if self.last_sample is not None else float("nan")
        self.last_sample = now
        d = self.out if self.out and len(self.out) >= 5 else [float("nan")] * 5
        ff = self.ff[0] if self.ff else 0.0
        c = self.command
        imu = self.imu
        diag = self.diagnostic
        diag = diag if diag is not None and len(diag) >= 7 else [math.nan] * 7
        imu_values = ([imu.yaw, imu.pitch, imu.roll, *imu.gyro,
                       getattr(imu, "gyro_timestamp_quarter_us", 0)] if imu else [math.nan] * 7)
        ages = [round(now - self.received_at[name], 4) if name in self.received_at else float("inf")
                for name in ("command", "out", "state")]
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
                          round(float(d[3]), 2), round(float(ff), 4),
                          round(float(c.gimbal_yaw), 4) if c else float("nan"),
                          round(float(c.gimbal_pitch), 4) if c else float("nan"),
                          int(c.tracking) if c else 0, *ages, ros_now_ns,
                          header_age(c, ros_now_ns), header_age(s, ros_now_ns), sample_dt,
                          *imu_values, header_age(imu, ros_now_ns),
                          now - self.received_at["imu"] if "imu" in self.received_at else math.nan,
                          *diag[1:5], now - diag[0]])
        cutoff = now - KEEP_SEC
        while self.rows and self.rows[0][0] < cutoff:
            self.rows.popleft()
        if now - self.last_flush > 2.0:
            # At most one snapshot is in flight: slow storage never builds up
            # an unbounded queue or stops the executor consuming sensor data.
            if self.pending_write is not None:
                if not self.pending_write.done():
                    return
                self.pending_write.result()  # Surface disk errors, not stale success.
            self.last_flush = now
            self.pending_write = self.writer.submit(write_snapshot, OUT, list(self.rows))

    def close_writer(self):
        self.writer.shutdown(wait=True)
        if self.pending_write is not None:
            self.pending_write.result()


def main():
    rclpy.init()
    n = Trace()
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.01)
    except KeyboardInterrupt:
        pass
    finally:
        n.close_writer()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
