# DBUS 遥控器解析结果（DT7 / ET08A 等）
# 对应 StandardRobotpp 里的 RC_ctrl_t

bool     online

int16[4] ch         # ch0..ch3，典型范围 [-660, 660]
int8[2]  s          # s0, s1 两个拨杆：1=上, 3=中, 2=下

int16    mouse_x
int16    mouse_y
int16    mouse_z
uint8    mouse_left
uint8    mouse_right
uint8    mouse_middle

uint16   key        # 键盘位图（含 W/S/A/D/Shift/Ctrl/Q/E/R/F/G/Z/X/C/V/B）

uint16   wheel      # 拨轮