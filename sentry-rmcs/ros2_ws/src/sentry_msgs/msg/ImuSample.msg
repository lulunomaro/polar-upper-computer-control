# BMI088 原始数据（由 C 板通过 librmcs 直接透传上来）
# 姿态解算（EKF/AHRS）在上位机做，所以这里只给原始值 + 板端时间戳

std_msgs/Header header

int16[3] accel_raw          # 原始加速度计数
int16[3] gyro_raw           # 原始陀螺仪数
uint32   accel_timestamp_quarter_us   # 板端时间戳，单位 0.25us
uint32   gyro_timestamp_quarter_us
uint16   temperature_raw    # BMI088 温度寄存器原始值
bool     temperature_valid