# 裁判系统状态（由 referee 节点解析后产出）
# 只保留哨兵决策/UI 需要的字段

std_msgs/Header header

bool     online
uint8    robot_id          # 己方机器人 ID
uint8    robot_level

# 血量
uint16   hp
uint16   max_hp

# 热量 / 弹量
uint16   shooter_heat_17mm
uint16   shooter_heat_limit
uint16   projectile_allowance_17mm

# 比赛
uint8    game_progress
uint16   stage_remain_time

# 功率 / 缓冲能量
float32  chassis_power_limit
float32  buffer_energy

# 阵营：0 = 红, 1 = 蓝
uint8    team_color