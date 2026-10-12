#!/usr/bin/env python3
"""Small encoder-coordinate step, using the bounded camera-rig controller only."""
import argparse
import csv
import math
import os
from pathlib import Path
import subprocess
import sys
import time

if os.environ.get("ROS_DOMAIN_ID") != "43":
    raise SystemExit("This probe requires the isolated camera ROS domain 43")

import rclpy
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
from rcl_interfaces.msg import Parameter as ParameterMsg
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sentry_msgs.msg import DjiMotorStateArray, GimbalState, ImuSample, LoopSignal, MotorCommandArray


class Probe:
    def __init__(self):
        self.node = rclpy.create_node("camera_rig_axis_probe")
        self.state = None
        self.motors = {}
        self.imu = None
        self.samples = []
        self.max_command = 0.0
        self.node.create_subscription(GimbalState, "/sentry/gimbal/state", self.on_state,
                                      qos_profile_sensor_data)
        self.node.create_subscription(DjiMotorStateArray, "/sentry/motors", self.on_motors,
                                      qos_profile_sensor_data)
        self.node.create_subscription(ImuSample, "/sentry/imu", self.on_imu,
                                      qos_profile_sensor_data)
        self.node.create_subscription(MotorCommandArray, "/sentry/gimbal/motor_commands", self.on_command, 10)
        self.pub = self.node.create_publisher(LoopSignal, "/sentry/test/loop_signal", 10)
        self.setter = self.node.create_client(SetParametersAtomically,
                                              "/gimbal_controller/set_parameters_atomically")

    def on_state(self, msg):
        self.state = (time.monotonic(), msg)

    def on_motors(self, msg):
        now = time.monotonic()
        self.motors = {m.motor_id: (now, m) for m in msg.motors if m.can_bus == 1}
        for _, m in self.motors.values():
            self.samples.append([now, "motor", m.motor_id, m.online, m.angle, m.velocity,
                                 m.raw_ecd, m.raw_rpm, m.raw_current])

    def on_imu(self, msg):
        now = time.monotonic()
        self.imu = msg
        self.samples.append([now, "imu", "", "", "", "", "", "", "",
                             *map(int, msg.accel_raw), *map(int, msg.gyro_raw)])

    def on_command(self, msg):
        for cmd in msg.commands:
            if math.isfinite(cmd.control_torque):
                self.max_command = max(self.max_command, abs(cmd.control_torque))
            self.samples.append([time.monotonic(), "command", cmd.motor_id, *([""] * 12),
                                 cmd.control_torque])

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.004)

    def params(self, values):
        if not self.setter.wait_for_service(timeout_sec=1.0):
            raise RuntimeError("controller parameter service unavailable")
        req = SetParametersAtomically.Request()
        req.parameters = [Parameter(k, value=v).to_parameter_msg() for k, v in values.items()]
        future = self.setter.call_async(req)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=1.0)
        if not future.done() or future.result() is None or not future.result().result.successful:
            raise RuntimeError("controller rejected parameters or timed out")

    def get(self, node, names):
        client = self.node.create_client(GetParameters, f"/{node}/get_parameters")
        if not client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError(f"{node} unavailable")
        req = GetParameters.Request(names=names)
        future = client.call_async(req)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=1.0)
        if not future.done() or future.result() is None:
            raise RuntimeError("parameter read timed out")
        return [Parameter.from_parameter_msg(ParameterMsg(name=n, value=v)).value
                for n, v in zip(names, future.result().values)]

    def feedback(self):
        now = time.monotonic()
        for motor_id in (1, 2):
            stamp, motor = self.motors.get(motor_id, (0, None))
            if (motor is None or not motor.online or now - stamp > 0.1
                    or not all(math.isfinite(v) for v in (motor.angle, motor.velocity))):
                raise RuntimeError(f"CAN1 ID {motor_id} feedback missing/stale")
        if self.state is None or now - self.state[0] > 0.1:
            raise RuntimeError("controller state stale")
        return self.state[1]

    def signal(self, axis, angle, enabled):
        msg = LoopSignal()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.loop = f"gimbal_{axis}_angle"
        msg.signal = float(angle)
        msg.enable = enabled
        self.pub.publish(msg)


def main():
    parser = argparse.ArgumentParser(description="Independent output closer; no motion entry point")
    parser.add_argument("--watchdog", action="store_true", required=True)
    parser.add_argument("--watchdog-seconds", type=float, default=5.)
    args = parser.parse_args()
    if not math.isfinite(args.watchdog_seconds) or not 5 <= args.watchdog_seconds <= 20:
        raise SystemExit("Watchdog deadline must be between 5 and 20 seconds")
    rclpy.init()
    probe = Probe()
    try:
        time.sleep(args.watchdog_seconds)
        probe.params({"enable_output": False})
    finally:
        probe.node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
