# 底盘状态（由 chassis_controller 产出）

std_msgs/Header header

# 实测速度（车体系）
float32 vx
float32 vy
float32 wz

# 目标速度
float32 ref_vx
float32 ref_vy
float32 ref_wz

# 四个轮的实测线速度 (m/s)
float32[4] wheel_velocity

# 小陀螺
bool     spin

uint8    MODE_IDLE    = 0
uint8    MODE_RC      = 1
uint8    MODE_AUTO    = 2
uint8    MODE_SPIN    = 3
uint8    MODE_ERROR   = 4
uint8    mode

# 功率
float32  power_limit     # W
float32  power_measured  # W
float32  buffer_energy   # J，超电剩余缓冲能量