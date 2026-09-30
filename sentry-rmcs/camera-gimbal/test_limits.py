#!/usr/bin/env python3
"""Controller-only regression in domain 143; no USB bridge or physical motors."""
import math
import os
import subprocess
import time

os.environ["ROS_DOMAIN_ID"] = "143"
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sentry_msgs.msg import DjiMotorState, DjiMotorStateArray, GimbalState, MotorCommandArray, RemoteControl

CONFIG = "/camera_gimbal.yaml"
BIN = "/opt/sentry_ws/install/lib"


def reject(package, executable, overrides, expected):
    result = subprocess.run(
        [f"{BIN}/{package}/{executable}", "--ros-args", "--params-file", CONFIG, *overrides],
        capture_output=True, text=True, timeout=5,
    )
    assert result.returncode != 0, result.stdout + result.stderr
    assert expected in result.stdout + result.stderr, result.stdout + result.stderr


reject("sentry_control", "gimbal_controller_node",
       ["-p", "yaw_lower_limit:=-1.0", "-p", "yaw_upper_limit:=1.0"], "span at most 90")
reject("sentry_control", "gimbal_controller_node",
       ["-p", "angle_feedback_source:=imu", "-p", "velocity_feedback_source:=imu"], "motor feedback")
reject("sentry_bridge", "sentry_bridge_node",
       ["-p", "motor_command_torque_limit:=1.2"], "invalid motor_command_torque_limit")
reject("sentry_bridge", "sentry_bridge_node",
       ["-p", "gimbal_pitch_motor_id:=1"], "distinct GM6020 IDs")

rclpy.init()
node = rclpy.create_node("camera_gimbal_limit_test")
motors_pub = node.create_publisher(DjiMotorStateArray, "/sentry/motors", qos_profile_sensor_data)
rc_pub = node.create_publisher(RemoteControl, "/sentry/remote_control", qos_profile_sensor_data)
states, commands = [], []
node.create_subscription(GimbalState, "/sentry/gimbal/state", states.append, qos_profile_sensor_data)
node.create_subscription(MotorCommandArray, "/sentry/gimbal/motor_commands", commands.append, 10)
motor_yaw = 0.0
stick = 0


def step(duration):
    end = time.monotonic() + duration
    while time.monotonic() < end:
        msg = DjiMotorStateArray()
        msg.header.stamp = node.get_clock().now().to_msg()
        for motor_id in (1, 2):
            motor = DjiMotorState()
            motor.can_bus = 1
            motor.motor_type = DjiMotorState.TYPE_M6020
            motor.motor_id = motor_id
            motor.online = True
            motor.angle = motor_yaw if motor_id == 1 else 0.0
            msg.motors.append(motor)
        motors_pub.publish(msg)
        rc = RemoteControl()
        rc.online = True
        rc.s = [3, 2]
        rc.ch = [stick, 0, 0, 0]
        rc_pub.publish(rc)
        rclpy.spin_once(node, timeout_sec=0.004)


with open("/tmp/camera_gimbal_limit_test.log", "w") as log:
    proc = subprocess.Popen([
        f"{BIN}/sentry_control/gimbal_controller_node", "--ros-args", "--params-file", CONFIG,
        "-p", "enable_output:=true", "-p", "require_arm_cycle:=false",
        "-p", "yaw_output_sign:=1.0", "-p", "pitch_output_sign:=1.0",
        "-p", "yaw_mid:=0.0", "-p", "pitch_mid:=0.0",
    ], stdout=log, stderr=subprocess.STDOUT)
    try:
        step(3.0)
        assert any(s.output_active for s in states), "simulated controller never became active"
        # An outward manual reference near each boundary must stay within the configured range.
        for sign in (1, -1):
            motor_yaw = sign * 0.255
            stick = sign * 660
            before = len(states)
            step(0.5)
            assert states[before:], "no controller state"
            assert all(abs(s.ref_yaw) <= 0.2618 for s in states[before:]), "reference crossed yaw limit"
        assert commands, "no motor commands"
        assert all(abs(c.control_torque) <= 0.020001 for msg in commands for c in msg.commands
                   if math.isfinite(c.control_torque)), "torque cap exceeded"
        motor_yaw = 0.30
        stick = 0
        step(0.5)
        assert not states[-1].output_active, "travel violation did not stop outputs"
        assert len(commands[-1].commands) == 2, "missing stopped motor commands"
        assert all(not math.isfinite(c.control_torque) or c.control_torque == 0.0
                   for c in commands[-1].commands), "nonzero torque after stop"
    finally:
        proc.terminate()
        proc.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
print("PASS: invalid profiles rejected, manual reference limited, travel violation stops both axes")
