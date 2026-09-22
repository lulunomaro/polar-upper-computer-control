
#!/usr/bin/env python3
"""Low-torque chassis kinematics pulse test. Never touches shoot motors."""
import argparse, json, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sentry_msgs.msg import SentryCommand, ChassisState

class Tester(Node):
    def __init__(self):
        super().__init__('chassis_kinematics_test')
        self.pub = self.create_publisher(SentryCommand, '/sentry/command', 10)
        self.state = None
        self.create_subscription(ChassisState, '/sentry/chassis/state', self.on_state, qos_profile_sensor_data)
    def on_state(self, m): self.state=m
    def cmd(self,vx,vy,wz,take=True):
        c=SentryCommand(); c.header.stamp=self.get_clock().now().to_msg()
        c.vx=float(vx); c.vy=float(vy); c.wz=float(wz)
        c.gimbal_yaw=c.gimbal_pitch=0.0; c.gimbal_valid=False
        c.tracking=False; c.fire=0; c.fric_on=False; c.take_over=bool(take)
        self.pub.publish(c)
    def run(self,a):
        samples=[]
        end=time.monotonic()+a.duration
        while rclpy.ok() and time.monotonic()<end:
            self.cmd(a.vx,a.vy,a.wz); rclpy.spin_once(self,timeout_sec=0.01)
            if self.state is not None:
                samples.append((float(self.state.vx),float(self.state.vy),float(self.state.wz),
                                [float(x) for x in self.state.wheel_velocity]))
        end=time.monotonic()+a.stop
        while rclpy.ok() and time.monotonic()<end:
            self.cmd(0,0,0); rclpy.spin_once(self,timeout_sec=0.01)
        # release and print one final safe state
        self.cmd(0,0,0,False); rclpy.spin_once(self,timeout_sec=0.05)
        s=self.state
        if samples:
            n=len(samples)
            mean=[sum(row[i] for row in samples)/n for i in range(3)]
            wmax=[max(abs(row[3][i]) for row in samples) for i in range(4)] if all(len(row[3])==4 for row in samples) else []
        else:
            mean=[None,None,None]; wmax=[]
        print(json.dumps({'cmd':[a.vx,a.vy,a.wz], 'samples':len(samples), 'mean':mean,
            'wheel_abs_max':wmax, 'mode':None if s is None else int(s.mode)}),flush=True)

ap=argparse.ArgumentParser()
ap.add_argument('--vx',type=float,default=0.0); ap.add_argument('--vy',type=float,default=0.0)
ap.add_argument('--wz',type=float,default=0.0); ap.add_argument('--duration',type=float,default=1.2)
ap.add_argument('--stop',type=float,default=0.8)
a=ap.parse_args()
rclpy.init(); n=Tester()
try: n.run(a)
finally: n.destroy_node(); rclpy.shutdown()
