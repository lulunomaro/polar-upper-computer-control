# 单个 DJI 电机（M3508 / M2006 / GM6020）的反馈状态
# 由 sentry_bridge 从 CAN 帧里解析出来后发布

uint8   CAN1 = 1
uint8   CAN2 = 2

uint8   TYPE_M2006   = 0
uint8   TYPE_M3508   = 1
uint8   TYPE_M6020   = 2

uint8   can_bus          # 来自哪条 CAN 总线 (CAN1 / CAN2)
uint8   motor_id         # 电机 ID (1..8)
uint8   motor_type       # TYPE_*

# 是否收到过有效反馈且没超时。
# ⚠️ 控制器**必须**先检查这个再闭环 —— 否则一旦某路反馈丢失，
#    控制量会基于恒为 0 的假反馈饱和输出（云台会直接顶到限位）。
bool    online

float32 angle            # rad   —— 已按减速比折算到输出端
float32 velocity         # rad/s —— 已按减速比折算到输出端
float32 torque           # N·m   —— 由原始电流按转矩常数折算
uint8   temperature      # 摄氏度

# 原始值，方便排查标定问题
uint16  raw_ecd
int16   raw_rpm
int16   raw_current