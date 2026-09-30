#!/usr/bin/env python3
"""Feed preview IMU snapshots only; no motor, aim, or firing commands are published."""
import math
import os

if os.environ.get("ROS_DOMAIN_ID") != "43":
    raise SystemExit("Camera preview requires isolated ROS domain 43")

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sentry_msgs.msg import Attitude
from std_msgs.msg import Float64MultiArray


def snapshot_data(msg):
    # SentryAdapter puts entries 4..6 directly into Eigen::Vector3d gyro_body.
    # These are body XYZ, in the same frame as the quaternion, not yaw/pitch/roll rates.
    if not all(math.isfinite(v) for v in (msg.yaw, msg.pitch, msg.roll, *msg.gyro)):
        return None
    cy, sy = math.cos(msg.yaw / 2), math.sin(msg.yaw / 2)
    cp, sp = math.cos(msg.pitch / 2), math.sin(msg.pitch / 2)
    cr, sr = math.cos(msg.roll / 2), math.sin(msg.roll / 2)
    return [sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy,
            *msg.gyro, float(msg.gyro_timestamp_quarter_us)]


def main():
    rclpy.init()
    node = rclpy.create_node("camera_gimbal_vision_preview")
    pub = node.create_publisher(Float64MultiArray, "/sentry/imu_raw", qos_profile_sensor_data)

    def on_attitude(msg):
        data = snapshot_data(msg)
        if data is not None:
            pub.publish(Float64MultiArray(data=data))

    node.create_subscription(Attitude, "/sentry/attitude", on_attitude, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
