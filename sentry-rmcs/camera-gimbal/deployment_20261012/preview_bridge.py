#!/usr/bin/env python3
"""Camera-rig preview commands: no feeder or firing requests."""
import os
if os.environ.get("ROS_DOMAIN_ID") != "43":
    raise SystemExit("Camera bridge requires isolated ROS domain 43")
from sentry_tuner import autoaim_bridge
original_send = autoaim_bridge.Bridge.send

def send_camera_command(self, yaw, pitch, tracking, fire):
    return original_send(self, yaw, pitch, tracking, False)

autoaim_bridge.Bridge.send = send_camera_command
if __name__ == "__main__":
    autoaim_bridge.main()
