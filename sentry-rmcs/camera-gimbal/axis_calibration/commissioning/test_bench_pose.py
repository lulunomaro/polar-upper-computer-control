#!/usr/bin/env python3
"""Domain 145, simulated motors only: hold a nonzero pose and stop at pitch limit."""
import math
import os
import subprocess
import time

os.environ["ROS_DOMAIN_ID"] = "145"
import rclpy
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sentry_msgs.msg import DjiMotorState, DjiMotorStateArray, GimbalState, MotorCommandArray

rclpy.init()
node = rclpy.create_node("camera_bench_pose_test")
pub = node.create_publisher(DjiMotorStateArray, "/sentry/motors", qos_profile_sensor_data)
states, commands = [], []
node.create_subscription(GimbalState, "/sentry/gimbal/state", states.append, qos_profile_sensor_data)
node.create_subscription(MotorCommandArray, "/sentry/gimbal/motor_commands", commands.append, 10)
pitch = -0.18

def spin(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        msg = DjiMotorStateArray()
        msg.header.stamp = node.get_clock().now().to_msg()
        for motor_id, angle in ((1, -0.03), (2, pitch)):
            m = DjiMotorState()
            m.can_bus, m.motor_id = 1, motor_id
            m.motor_type = DjiMotorState.TYPE_M6020
            m.online, m.angle = True, angle
            msg.motors.append(m)
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.004)

with open("/tmp/camera_bench_pose_test.log", "w") as log:
    proc = subprocess.Popen([
        "/opt/sentry_ws/install/lib/sentry_control/gimbal_controller_node", "--ros-args",
        "--params-file", "/camera_gimbal.yaml", "-p", "enable_output:=true",
        "-p", "require_arm_cycle:=false", "-p", "bench_no_rc:=true",
        "-p", "bench_sw_sc:=3", "-p", "yaw_mid:=0.0", "-p", "pitch_mid:=0.0",
        "-p", "yaw_output_sign:=1.0", "-p", "pitch_output_sign:=1.0",
    ], stdout=log, stderr=subprocess.STDOUT)
    try:
        spin(3.0)
        active = [s for s in states if s.output_active]
        assert active and active[-1].initialized, "bench did not initialize"
        assert all(abs(s.ref_yaw + .03) < 1e-5 and abs(s.ref_pitch + .18) < 1e-5
                   for s in active), "INIT tried to recenter"
        assert all(abs(c.control_torque) < 1e-5 for msg in commands for c in msg.commands
                   if math.isfinite(c.control_torque)), "unexpected movement command at entry"
        client = node.create_client(SetParametersAtomically, "/gimbal_controller/set_parameters_atomically")
        assert client.wait_for_service(timeout_sec=1), "parameter service missing"
        request = SetParametersAtomically.Request()
        request.parameters = [Parameter("max_gimbal_torque", value=.13).to_parameter_msg()]
        future = client.call_async(request)
        spin(.2)
        assert future.done() and not future.result().result.successful, "bench cap could be bypassed live"
        request.parameters = [Parameter("max_gimbal_torque", value=.1).to_parameter_msg()]
        future = client.call_async(request)
        spin(.2)
        assert future.done() and future.result().result.successful, "new bounded camera cap was rejected"
        for value in (.8, .5):
            request.parameters = [Parameter("max_abs_feedback_vel", value=value).to_parameter_msg()]
            future = client.call_async(request)
            spin(.2)
            assert future.done() and future.result().result.successful, "default overspeed threshold could not be restored"
        pitch = -0.30
        spin(.5)
        assert not states[-1].output_active, "pitch travel violation did not stop"
        assert all(not math.isfinite(c.control_torque) or c.control_torque == 0
                   for c in commands[-1].commands), "nonzero command after violation"
    finally:
        proc.terminate()
        proc.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
print("PASS: no recenter on bench entry, mechanical mids unchanged, pitch violation stops")
