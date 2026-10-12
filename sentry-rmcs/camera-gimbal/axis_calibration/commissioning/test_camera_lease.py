"""Domain 147, simulated controller only: camera output lease expires and updates parameter state."""
import os
import subprocess
import time

os.environ["ROS_DOMAIN_ID"] = "147"
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sentry_msgs.msg import DjiMotorState, DjiMotorStateArray, GimbalState

rclpy.init()
node = rclpy.create_node("camera_lease_test")
pub = node.create_publisher(DjiMotorStateArray, "/sentry/motors", qos_profile_sensor_data)
states = []
node.create_subscription(GimbalState, "/sentry/gimbal/state", states.append, qos_profile_sensor_data)

def feed(seconds, speed):
    end = time.monotonic()+seconds
    while time.monotonic() < end:
        msg = DjiMotorStateArray()
        for axis in (1, 2):
            motor = DjiMotorState()
            motor.can_bus = 1
            motor.motor_id = axis
            motor.motor_type = DjiMotorState.TYPE_M6020
            motor.online = True
            motor.velocity = speed if axis == 1 else 0.
            msg.motors.append(motor)
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=.002)

with open("/tmp/camera_lease_test.log", "w") as log:
    proc = subprocess.Popen([
        "/opt/sentry_ws/install/lib/sentry_control/gimbal_controller_node",
        "--ros-args", "--params-file", "/camera_gimbal.yaml",
        "-p", "yaw_mid:=0.0", "-p", "pitch_mid:=0.0",
        "-p", "motor_velocity_filter_sec:=0.1",
        "-p", "camera_output_lease_sec:=1.0",
        "-p", "bench_no_rc:=true", "-p", "bench_sw_sc:=3",
        "-p", "require_arm_cycle:=false", "-p", "enable_output:=true",
        "-p", "yaw_output_sign:=1.0", "-p", "pitch_output_sign:=1.0",
    ], stdout=log, stderr=subprocess.STDOUT)
    try:
        feed(.6, 0.)
        assert states and states[-1].output_active, "simulated output never active"
        feed(.9, 0.)
        assert not states[-1].output_active, "camera lease did not stop output"
        from rcl_interfaces.srv import GetParameters
        client = node.create_client(GetParameters, '/gimbal_controller/get_parameters')
        assert client.wait_for_service(timeout_sec=1.)
        request = GetParameters.Request(names=['enable_output'])
        future = client.call_async(request)
        feed(.2, 0.)
        assert future.done() and future.result().values[0].bool_value is False, 'UI parameter remained enabled after expiry'
    finally:
        proc.terminate()
        proc.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
print("PASS: camera lease stops simulated output and updates enable_output parameter")
