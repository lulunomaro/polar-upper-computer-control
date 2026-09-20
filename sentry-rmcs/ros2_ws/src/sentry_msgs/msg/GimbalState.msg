# 云台状态（由 gimbal_controller 产出）

std_msgs/Header header

float32 yaw
float32 pitch
float32 yaw_velocity
float32 pitch_velocity

float32 ref_yaw
float32 ref_pitch

uint8   AIM_SEARCHING = 0
uint8   AIM_TRACKING  = 1
uint8   aim_mode

uint8   MODE_ZERO_FORCE = 0
uint8   MODE_IMU        = 1
uint8   MODE_INIT       = 2
uint8   MODE_RC_ERR     = 3
uint8   MODE_AUTO_AIM   = 4
uint8   MODE_ERROR      = 5
uint8   mode

bool    initialized

bool    output_enabled
bool    output_armed
bool    output_active
