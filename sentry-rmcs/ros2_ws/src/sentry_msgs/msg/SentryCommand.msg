# 上层（自瞄 / 导航 / 决策）下发给哨兵整车的指令
# 对应 StandardRobotpp 里的 RobotCmdData_t / ROBOT_CMD_DATA 报文

std_msgs/Header header

# 底盘
float32  vx              # m/s   前向
float32  vy              # m/s   右向
float32  wz              # rad/s 自转（小陀螺）

# 云台（绝对角度，NUC 侧闭环）
float32  gimbal_yaw      # rad
float32  gimbal_pitch    # rad
bool     gimbal_valid    # false 时云台退回遥控器控制

# 射击
bool     tracking        # 自瞄是否锁定
uint8    fire            # 0=不开火 1=单发 2=连发
bool     fric_on         # 摩擦轮开关

# 控制权
bool     take_over       # true 时上位机完全接管，false 时回到遥控器