"""Passive 20 second raw sensor capture. No actuator publisher or parameter changes."""
import csv,json,os,sys,time
from pathlib import Path
if os.environ.get('ROS_DOMAIN_ID')!='43':raise SystemExit('requires isolated camera ROS domain43')
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sentry_msgs.msg import ImuSample,Attitude,DjiMotorStateArray,GimbalState
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import Parameter
root=Path(sys.argv[1]);root.mkdir(parents=True,exist_ok=True)
rclpy.init();node=rclpy.create_node('camera_simulation_capture')
files=[];counts={};writers={}
headers={
 'imu':['receipt_monotonic_ns','wall_time_ns','header_sec','header_nsec','gyro_timestamp_quarter_us','accel_timestamp_quarter_us','ax_raw','ay_raw','az_raw','gx_raw','gy_raw','gz_raw','temperature_raw','temperature_valid'],
 'attitude':['receipt_monotonic_ns','wall_time_ns','gyro_timestamp_quarter_us','yaw_rad','pitch_rad','roll_rad','gx_rad_s','gy_rad_s','gz_rad_s','ax_m_s2','ay_m_s2','az_m_s2','gyro_bias_yaw_rad_s','temperature_c'],
 'motors':['receipt_monotonic_ns','wall_time_ns','can_bus','motor_id','motor_type','online','raw_ecd','raw_rpm','raw_current','angle_rad','velocity_rad_s'],
 'state':['receipt_monotonic_ns','wall_time_ns','enabled','active','yaw_rad','pitch_rad','ref_yaw_rad','ref_pitch_rad','yaw_velocity_rad_s','pitch_velocity_rad_s']}
for name,header in headers.items():
    f=(root/(name+'.csv')).open('w',newline='');files.append(f)
    writers[name]=csv.writer(f);writers[name].writerow(header);counts[name]=0

def stamp():return [time.monotonic_ns(),time.time_ns()]
def put(name,row):writers[name].writerow(row);counts[name]+=1

def imu(m):put('imu',stamp()+[m.header.stamp.sec,m.header.stamp.nanosec,m.gyro_timestamp_quarter_us,m.accel_timestamp_quarter_us,*m.accel_raw,*m.gyro_raw,m.temperature_raw,m.temperature_valid])
def attitude(m):put('attitude',stamp()+[m.gyro_timestamp_quarter_us,m.yaw,m.pitch,m.roll,*m.gyro,*m.accel,m.gyro_bias_yaw,m.temperature])
def motors(m):
    t=stamp()
    for x in m.motors:
        if x.can_bus==1 and x.motor_type==2 and x.motor_id in (1,2):put('motors',t+[x.can_bus,x.motor_id,x.motor_type,x.online,x.raw_ecd,x.raw_rpm,x.raw_current,x.angle,x.velocity])
def state(m):put('state',stamp()+[m.output_enabled,m.output_active,m.yaw,m.pitch,m.ref_yaw,m.ref_pitch,m.yaw_velocity,m.pitch_velocity])
for kind,topic,callback in ((ImuSample,'/sentry/imu',imu),(Attitude,'/sentry/attitude',attitude),(DjiMotorStateArray,'/sentry/motors',motors),(GimbalState,'/sentry/gimbal/state',state)):
    node.create_subscription(kind,topic,callback,qos_profile_sensor_data)
params={}
for target,names in (('auto_aim_capturer',['framerate','exposure_us','gain','delay_ms','camera_name','invert_image','use_hardware_sync']),('sentry_bridge',['board_serial','motor_layout','motor_publish_rate','transmit_rate','camera_exposure_gpio']),('imu_ekf',['gyro_bias_yaw','gyro_lsb_per_dps','accel_lsb_per_g','imu_axis_map']),('gimbal_controller',['enable_output','max_gimbal_torque','yaw_angle_max_out','pitch_angle_max_out','yaw_lower_limit','yaw_upper_limit','pitch_lower_limit','pitch_upper_limit'])):
    client=node.create_client(GetParameters,'/'+target+'/get_parameters')
    if client.wait_for_service(timeout_sec=1.):
        f=client.call_async(GetParameters.Request(names=names));rclpy.spin_until_future_complete(node,f,timeout_sec=1.)
        if f.done() and f.result():
            params[target]={name:Parameter.from_parameter_msg(__import__('rcl_interfaces.msg',fromlist=['Parameter']).Parameter(name=name,value=v)).value for name,v in zip(names,f.result().values)}
    node.destroy_client(client)
start=time.monotonic();start_wall=time.time()
try:
    while time.monotonic()-start<20:rclpy.spin_once(node,timeout_sec=.003)
finally:
    for f in files:f.close()
    summary={'start_wall_seconds':start_wall,'duration_seconds':time.monotonic()-start,'counts':counts,'parameters':params,'stationary_operator_confirmation':False,'camera_extrinsics_verified':False,'publishes_motor_commands':False}
    (root/'capture.json').write_text(json.dumps(summary,indent=2,default=lambda value:list(value))+'\n')
    node.destroy_node();rclpy.try_shutdown()
print(json.dumps(summary,default=lambda value:list(value)))
