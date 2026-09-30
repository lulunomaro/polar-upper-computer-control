#!/usr/bin/env python3
"""IMU node integration with simulated pitch motion, domain 144, no USB bridge."""
import math
import os
import subprocess
import time

os.environ["ROS_DOMAIN_ID"] = "144"
import rclpy
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sentry_msgs.msg import Attitude, ImuSample

BIN = "/opt/sentry_ws/install/lib/sentry_control/imu_ekf_node"
rclpy.init()
node = rclpy.create_node("imu_frame_test")
pub = node.create_publisher(ImuSample, "/sentry/imu", qos_profile_sensor_data)
samples = []
node.create_subscription(Attitude, "/sentry/attitude", samples.append, qos_profile_sensor_data)


def segment(seconds, start_angle=0.0, rate=0.0):
    begin = time.monotonic()
    while time.monotonic() - begin < seconds:
        theta = start_angle + rate * (time.monotonic() - begin)
        msg = ImuSample()
        msg.accel_raw = [round(-5461.333333 * math.sin(theta)), 0,
                         round(5461.333333 * math.cos(theta))]
        msg.gyro_raw = [0, round(rate * 180 / math.pi * 16.384), 0]
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.005)


try:
    for camera in (False, True):
        samples.clear()
        args = [BIN]
        if camera:
            args += ["--ros-args", "-p", "imu_axis_map:=[1,2,3]"]
        with open(f"/tmp/imu_frame_{camera}.log", "w") as handle:
            proc = subprocess.Popen(args, stdout=handle, stderr=subprocess.STDOUT)
            try:
                segment(1.0)
                samples.clear()
                segment(0.5, rate=0.2)
                assert samples, "no IMU attitude output"
                last = samples[-1]
                if camera:
                    assert last.pitch > 0.05 and abs(last.roll) < 0.015, "camera pitch became roll"
                    assert last.pitch_vel > 0.15 and abs(last.roll_vel) < 0.015, "camera velocity axes wrong"
                else:
                    assert last.roll > 0.05 and abs(last.pitch) < 0.015, "legacy sentry mapping changed"
                    assert last.roll_vel > 0.15 and abs(last.pitch_vel) < 0.015, "legacy velocity axes changed"
                client = node.create_client(SetParameters, "/imu_ekf/set_parameters")
                assert client.wait_for_service(timeout_sec=1)
                req = SetParameters.Request()
                req.parameters = [Parameter("imu_axis_map", value=[1, 2, 3]).to_parameter_msg()]
                future = client.call_async(req)
                rclpy.spin_until_future_complete(node, future, timeout_sec=1)
                assert future.done() and not future.result().results[0].successful, "mount mapping changed live"
                print(f"PASS {'camera' if camera else 'legacy'}: pitch={last.pitch:.4f} roll={last.roll:.4f}")
            finally:
                proc.terminate()
                proc.wait(timeout=3)
finally:
    node.destroy_node()
    rclpy.shutdown()
