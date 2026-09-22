# 姿态解算结果（由 imu_ekf 节点产出，SI 单位）
# 对应原 IMU_solve.c 的 INS_t / IMU_Data_t

std_msgs/Header header

# C 板 BMI088 陀螺仪采样时间戳（0.25us/LSB，32bit 循环）
uint32 gyro_timestamp_quarter_us

float32 yaw          # rad   [-pi, pi]
float32 pitch        # rad
float32 roll         # rad

float32 yaw_vel      # rad/s 机体系
float32 pitch_vel
float32 roll_vel

float32[3] accel     # m/s^2
float32[3] gyro      # rad/s

float32 gyro_bias_yaw     # rad/s 估计出的 yaw 零飘
float32 temperature       # 摄氏度，无效时为 NaN