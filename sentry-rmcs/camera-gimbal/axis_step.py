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
    ap = argparse.ArgumentParser()
    ap.add_argument("--axis", choices=("yaw", "pitch"), default="yaw")
    ap.add_argument("--output", default="/data/axis_step.csv")
    ap.add_argument("--watchdog", action="store_true")
    ap.add_argument("--check-only", action="store_true")
    ap.add_argument("--cap", type=float, default=0.002)
    args = ap.parse_args()
    if not math.isfinite(args.cap) or not 0.002 <= args.cap <= 0.02:
        raise SystemExit("Probe cap must be finite, between 0.002 and 0.02")
    rclpy.init()
    probe = Probe()
    if args.watchdog:
        try:
            # Independent local process closes the output even if the probe is killed.
            time.sleep(5.0)
            probe.params({"enable_output": False})
        finally:
            probe.node.destroy_node()
            rclpy.shutdown()
        return
    watchdog = None
    try:
        probe.spin(0.5)
        board, layout, cap = probe.get("sentry_bridge", ["board_serial", "motor_layout",
                                                       "motor_command_torque_limit"])
        if (board != "D4-484B-453B-39C3-DDB8-D4F9-A11E" or layout != "camera_gimbal"
                or not 0 < cap <= 0.02):
            raise RuntimeError("wrong board/profile or excessive bridge output limit")
        feedback_source, limited, lower, upper = probe.get("gimbal_controller", [
            "angle_feedback_source", "yaw_travel_limit_enabled", "yaw_lower_limit", "yaw_upper_limit"])
        if feedback_source != "motor" or not limited or not 0 < upper - lower <= math.pi / 2:
            raise RuntimeError("camera travel/feedback guards missing")
        state = probe.feedback()
        if state.output_enabled or state.output_active:
            raise RuntimeError("controller must initially be disabled")
        if abs(state.yaw) > 0.025 or abs(state.pitch) > 0.025:
            raise RuntimeError("rig is not near its configured mechanical center")
        baseline = {i: probe.motors[i][1].angle for i in (1, 2)}
        start_angle = state.yaw if args.axis == "yaw" else state.pitch
        if args.check_only:
            print("PASS: independent profile, travel limits, disabled output, and both motor feedback", flush=True)
            return
        probe.params({"enable_output": False, "bench_no_rc": True, "bench_sw_sc": 3,
                      "require_arm_cycle": False, "yaw_output_sign": 1.0 if args.axis == "yaw" else 0.0,
                      "pitch_output_sign": 1.0 if args.axis == "pitch" else 0.0,
                      "max_gimbal_torque": args.cap,
                      f"{args.axis}_velocity_kp": args.cap / 0.04})
        watchdog = subprocess.Popen([sys.executable, __file__, "--watchdog"])
        probe.params({"enable_output": True})
        print(f"START {args.axis}: +0.02 rad, output cap {args.cap}, local watchdog 5 s", flush=True)
        t0 = time.monotonic()
        active_seen = False
        while time.monotonic() - t0 < 3.0:
            probe.spin(0.01)
            state = probe.feedback()
            if probe.max_command > args.cap + 1e-6:
                raise RuntimeError("controller command exceeded probe cap")
            elapsed = time.monotonic() - t0
            if state.output_active:
                active_seen = True
            elif active_seen or elapsed > 1.0:
                raise RuntimeError("controller inactive/faulted")
            for motor_id, (_, motor) in probe.motors.items():
                delta = math.atan2(math.sin(motor.angle - baseline[motor_id]),
                                   math.cos(motor.angle - baseline[motor_id]))
                if abs(delta) > 0.045 or abs(motor.velocity) > 0.22:
                    raise RuntimeError("motion exceeded first-probe guard")
            # Slow ramp to a one-degree step, then release the injection.
            target = start_angle + 0.02 * min(1.0, max(0.0, elapsed - 0.5) / 1.0)
            probe.signal(args.axis, target, True)
        end = probe.motors[1 if args.axis == "yaw" else 2][1].angle
        print(f"END encoder delta={end - baseline[1 if args.axis == 'yaw' else 2]:+.6f} rad, "
              f"max_command={probe.max_command:.6f}", flush=True)
    finally:
        try:
            probe.params({"enable_output": False})
            probe.signal(args.axis, 0.0, False)
            probe.params({"yaw_output_sign": 0.0, "pitch_output_sign": 0.0,
                          "bench_no_rc": False, "bench_sw_sc": -1, "require_arm_cycle": True,
                          "max_gimbal_torque": 0.02, f"{args.axis}_velocity_kp": 0.05})
        finally:
            if watchdog is not None:
                watchdog.wait(timeout=8)
            out = Path(args.output)
            out.parent.mkdir(parents=True, exist_ok=True)
            with out.open("w", newline="") as handle:
                writer = csv.writer(handle)
                writer.writerow(["monotonic_s", "kind", "motor_id", "online", "angle_rad", "velocity_rad_s",
                                 "raw_ecd", "raw_rpm", "raw_current", "ax", "ay", "az", "gx", "gy", "gz",
                                 "command_equivalent"])
                writer.writerows(probe.samples)
            probe.node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
