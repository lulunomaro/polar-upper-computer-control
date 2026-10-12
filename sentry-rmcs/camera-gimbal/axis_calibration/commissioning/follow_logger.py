"""Passive 100 Hz CSV capture, waiting for first activation before the 10 minute timer."""
import csv
import math
from pathlib import Path
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sentry_msgs.msg import GimbalState, ImuSample, DjiMotorStateArray, SentryCommand
from std_msgs.msg import Float64MultiArray

rclpy.init()
node = rclpy.create_node('camera_follow_logger')
latest = {}
for kind, topic, key in (
    (GimbalState, '/sentry/gimbal/state', 'state'),
    (ImuSample, '/sentry/imu', 'imu'),
    (DjiMotorStateArray, '/sentry/motors', 'motors'),
    (SentryCommand, '/sentry/command', 'command'),
    (Float64MultiArray, '/sentry/autoaim_out', 'vision')):
    node.create_subscription(kind, topic, lambda msg, k=key: latest.update({k: (time.monotonic(), msg)}), qos_profile_sensor_data)
directory = Path('/data/current_board/follow_' + time.strftime('%Y%m%dT%H%M%S'))
directory.mkdir(parents=True, exist_ok=True)
start, active_start, next_row = time.monotonic(), None, 0.
with (directory / 'feedback_100hz.csv').open('w', newline='') as stream:
    writer = csv.writer(stream)
    writer.writerow(['receipt_monotonic_s','wall_time_s','state_age_s','enabled','active','mode','aim_mode',
        'yaw','pitch','ref_yaw','ref_pitch','yaw_velocity','pitch_velocity',
        'yaw_ecd','yaw_rpm','yaw_current','yaw_online','pitch_ecd','pitch_rpm','pitch_current','pitch_online',
        'imu_age_s','ax','ay','az','gx','gy','gz','gyro_timestamp_quarter_us',
        'command_age_s','command_yaw','command_pitch','tracking','fire',
        'vision_age_s','dx','dy','dz','control','shoot_request'])
    print('100 Hz feedback logger ready:', directory, flush=True)
    while True:
        rclpy.spin_once(node, timeout_sec=.004)
        now = time.monotonic()
        if now - start > 1800 or (active_start is not None and now - active_start > 610):
            break
        if now < next_row or 'state' not in latest:
            continue
        next_row = now + .01
        stamp, s = latest['state']
        if s.output_enabled and active_start is None:
            active_start = now
        row = [now,time.time(),now-stamp,s.output_enabled,s.output_active,s.mode,s.aim_mode,
            s.yaw,s.pitch,s.ref_yaw,s.ref_pitch,s.yaw_velocity,s.pitch_velocity]
        motors = latest.get('motors', (now, None))[1]
        for motorid in (1,2):
            motor = next((m for m in motors.motors if m.can_bus==1 and m.motor_type==2 and m.motor_id==motorid), None) if motors else None
            row += [motor.raw_ecd,motor.raw_rpm,motor.raw_current,motor.online] if motor else ['']*4
        stamp, m = latest.get('imu', (now, None))
        row += [now-stamp,*m.accel_raw,*m.gyro_raw,m.gyro_timestamp_quarter_us] if m else ['']*8
        stamp, c = latest.get('command', (now, None))
        row += [now-stamp,c.gimbal_yaw,c.gimbal_pitch,c.tracking,c.fire] if c else ['']*5
        stamp, v = latest.get('vision', (now,None))
        row += [now-stamp,*v.data[:5]] if v and len(v.data)>=5 else ['']*6
        writer.writerow(row)
        if int(now*10) != int((now-.01)*10):
            stream.flush()
node.destroy_node()
rclpy.shutdown()
