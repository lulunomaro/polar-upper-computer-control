
#!/usr/bin/env python3
"""Low-torque chassis pulse test. Never touches shoot motors."""
import time
import rclpy
from rclpy.node import Node
from sentry_msgs.msg import SentryCommand, ChassisState

class Tester(Node):
    def __init__(self):
        super().__init__('chassis_pulse_test')
        self.pub = self.create_publisher(SentryCommand, '/sentry/command', 10)
        self.state = None
        self.create_subscription(ChassisState, '/sentry/chassis/state', self.on_state, 10)

    def on_state(self, msg):
        self.state = msg

    def send(self, vx):
        cmd = SentryCommand()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.vx = float(vx)
        cmd.vy = 0.0
        cmd.wz = 0.0
        cmd.gimbal_yaw = 0.0
        cmd.gimbal_pitch = 0.0
        cmd.gimbal_valid = False
        cmd.tracking = False
        cmd.fire = 0
        cmd.fric_on = False
        cmd.take_over = True
        self.pub.publish(cmd)

    def run(self):
        # 0.10 m/s for 1.5 s, then brake for 1.0 s.
        deadline = time.monotonic() + 1.5
        while rclpy.ok() and time.monotonic() < deadline:
            self.send(0.10)
            rclpy.spin_once(self, timeout_sec=0.01)
        deadline = time.monotonic() + 1.0
        while rclpy.ok() and time.monotonic() < deadline:
            self.send(0.0)
            rclpy.spin_once(self, timeout_sec=0.01)
        # Explicitly release takeover and leave a final zero command.
        cmd = SentryCommand()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.vx = cmd.vy = cmd.wz = 0.0
        cmd.gimbal_yaw = cmd.gimbal_pitch = 0.0
        cmd.gimbal_valid = False
        cmd.tracking = False
        cmd.fire = 0
        cmd.fric_on = False
        cmd.take_over = False
        self.pub.publish(cmd)
        if self.state is not None:
            print('final_mode', self.state.mode, 'final_vx', self.state.vx,
                  'wheel_vel', list(self.state.wheel_velocity), flush=True)

rclpy.init()
n=Tester()
try: n.run()
finally:
    n.destroy_node(); rclpy.shutdown()
