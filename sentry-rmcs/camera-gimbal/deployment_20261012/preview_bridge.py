#!/usr/bin/env python3
"""Camera-rig preview commands: no feeder or firing requests."""
import os
import copy
import math
if os.environ.get("ROS_DOMAIN_ID") != "43":
    raise SystemExit("Camera bridge requires isolated ROS domain 43")
from sentry_tuner import autoaim_bridge
original_send = autoaim_bridge.Bridge.send
original_att = autoaim_bridge.Bridge.on_att


def camera_attitude(self, msg):
    # Current board is inverted around its forward X axis relative to the camera.
    # q_camera = q_board * Rx(pi); gyro/acceleration must change body frame too.
    corrected = copy.deepcopy(msg)
    corrected.roll = math.atan2(math.sin(msg.roll + math.pi), math.cos(msg.roll + math.pi))
    corrected.gyro = [msg.gyro[0], -msg.gyro[1], -msg.gyro[2]]
    corrected.accel = [msg.accel[0], -msg.accel[1], -msg.accel[2]]
    return original_att(self, corrected)

def send_camera_command(self, yaw, pitch, tracking, fire):
    return original_send(self, yaw, pitch, tracking, False)

autoaim_bridge.Bridge.send = send_camera_command
autoaim_bridge.Bridge.on_att = camera_attitude
if __name__ == "__main__":
    autoaim_bridge.main()
