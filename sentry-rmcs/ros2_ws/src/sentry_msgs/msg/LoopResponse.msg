# 某个控制环的实时响应（控制器发布，sentry_tuner 订阅并记录）
#
# 回环命名约定：
#   "chassis_velocity"   底盘速度环（整体）
#   "chassis_wheel0..3"  四个驱动轮速度环
#   "gimbal_yaw_angle"   云台 yaw 角度环
#   "gimbal_yaw_vel"     云台 yaw 角速度环
#   "gimbal_pitch_angle" 云台 pitch 角度环
#   "gimbal_pitch_vel"   云台 pitch 角速度环
#   "shoot_friction_l"   左摩擦轮速度环
#   "shoot_friction_r"   右摩擦轮速度环
#   "shoot_trigger"      拨弹盘速度环

std_msgs/Header header

string  loop
float32 setpoint      # 目标值
float32 feedback      # 实测值
float32 output        # 控制器输出（控制器量纲：云台/底盘/射击都是输出端转矩 N·m，不是 CAN 原始电流）
float32 error         # setpoint - feedback