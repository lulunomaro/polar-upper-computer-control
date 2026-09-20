# 射击状态（由 shoot_controller 产出）

std_msgs/Header header

float32[2] friction_velocity   # rad/s
float32    trigger_velocity

float32    ref_friction
float32    ref_trigger

uint16     heat            # 当前热量
uint16     heat_limit
uint16     heat_remaining  # 还能打几发

uint8      MODE_SAFE      = 0
uint8      MODE_LOAD_STOP = 1   # 摩擦轮开、不拨弹
uint8      MODE_LOAD_READY= 2   # 待发
uint8      MODE_LOAD_FIRE = 3   # 连续发射
uint8      MODE_LOAD_SINGLE=4   # 单发
uint8      MODE_ERROR     = 5
uint8      mode

bool       anti_jam_active   # 防堵转是否正在反转