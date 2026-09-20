# 单个电机的控制量
#
# 用**输出端转矩 (N·m)**，不是 CAN 原始电流。
# 设备层（sentry_bridge）独占 raw ↔ SI 的换算，控制器不碰 CAN 语义。
#
# ⚠️ 必须带 motor_type：实车 CAN2 上 GM6020 id1/2 与 M3508 id1/2 **ID 相同**
#    （靠控制帧区分：GM6020 走 0x1FF 电压帧，M3508 走 0x200 电流帧）。
#    只用 (can_bus, motor_id) 路由会把云台指令打到摩擦轮上。
#
# NaN 表示"无效/不要动"，bridge 会把它变成 0 电流。

uint8   can_bus
uint8   motor_type      # 0=M2006 1=M3508 2=GM6020，见 DjiMotorState.msg
uint8   motor_id
float64 control_torque