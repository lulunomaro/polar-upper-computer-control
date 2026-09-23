#!/usr/bin/env python3
"""Read-only 100 Hz near-range autoaim trace, including commanded yaw torque."""

import argparse
import csv
import math
import pathlib
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sentry_msgs.msg import GimbalState, MotorCommandArray, SentryCommand
from std_msgs.msg import Float64MultiArray


BEST_EFFORT = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
FIELDS = (
    "t", "ros_ns", "yaw", "yaw_vel", "ref_yaw", "pitch", "pitch_vel", "ref_pitch",
    "aim_mode", "mode", "output_active", "state_age", "yaw_torque", "pitch_torque",
    "torque_age", "raw_control", "raw_age", "bridge_state", "bridge_age",
    "cmd_yaw", "cmd_pitch", "cmd_tracking", "cmd_age",
)


class Recorder(Node):
    def __init__(self):
        super().__init__("near_fast_torque_trace")
        self.latest = {}
        self.received = {}
        self.create_subscription(GimbalState, "/sentry/gimbal/state",
                                 lambda m: self.save("state", m), qos_profile_sensor_data)
        self.create_subscription(MotorCommandArray, "/sentry/gimbal/motor_commands",
                                 lambda m: self.save("motor", m), BEST_EFFORT)
        self.create_subscription(Float64MultiArray, "/sentry/autoaim_out",
                                 lambda m: self.save("raw", m), BEST_EFFORT)
        self.create_subscription(Float64MultiArray,
                                 "/sentry/autoaim_bridge_diagnostics",
                                 lambda m: self.save("bridge", m), BEST_EFFORT)
        self.create_subscription(SentryCommand, "/sentry/command",
                                 lambda m: self.save("cmd", m), qos_profile_sensor_data)

    def save(self, name, msg):
        self.latest[name] = msg
        self.received[name] = time.monotonic()

    def age(self, name, now):
        return now - self.received[name] if name in self.received else math.nan

    def row(self, now):
        state = self.latest.get("state")
        motor = self.latest.get("motor")
        raw = self.latest.get("raw")
        bridge = self.latest.get("bridge")
        cmd = self.latest.get("cmd")
        yaw_torque = math.nan
        pitch_torque = math.nan
        if motor is not None:
            for item in motor.commands:
                if item.motor_type == 2 and item.motor_id == 1:
                    yaw_torque = item.control_torque
                elif item.motor_type == 2 and item.motor_id == 2:
                    pitch_torque = item.control_torque
        raw_data = raw.data if raw is not None else ()
        bridge_data = bridge.data if bridge is not None else ()
        return (
            now, self.get_clock().now().nanoseconds,
            state.yaw if state else math.nan,
            state.yaw_velocity if state else math.nan,
            state.ref_yaw if state else math.nan,
            state.pitch if state else math.nan,
            state.pitch_velocity if state else math.nan,
            state.ref_pitch if state else math.nan,
            state.aim_mode if state else -1,
            state.mode if state else -1,
            int(state.output_active) if state else -1,
            self.age("state", now), yaw_torque, pitch_torque, self.age("motor", now),
            raw_data[3] if len(raw_data) > 3 else math.nan,
            self.age("raw", now),
            bridge_data[1] if len(bridge_data) > 1 else math.nan,
            self.age("bridge", now),
            cmd.gimbal_yaw if cmd else math.nan,
            cmd.gimbal_pitch if cmd else math.nan,
            int(cmd.tracking) if cmd else -1,
            self.age("cmd", now),
        )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--duration", type=float, default=90.0)
    args = parser.parse_args()
    path = pathlib.Path(args.output)
    path.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Recorder()
    start = time.monotonic()
    tick = start
    last_report = start
    rows = 0
    try:
        with path.open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(FIELDS)
            while time.monotonic() - start < args.duration:
                rclpy.spin_once(node, timeout_sec=0.001)
                now = time.monotonic()
                if now >= tick:
                    writer.writerow(node.row(now))
                    rows += 1
                    tick += 0.01
                    if tick < now - 0.01:
                        tick = now + 0.01
                if now - last_report >= 2.0:
                    file.flush()
                    print("TRACE", rows, "ages", *(round(node.age(name, now), 3)
                          for name in ("state", "motor", "raw", "bridge", "cmd")),
                          flush=True)
                    last_report = now
    finally:
        node.destroy_node()
        rclpy.shutdown()
    print("SAVED", str(path), rows, flush=True)


if __name__ == "__main__":
    main()
