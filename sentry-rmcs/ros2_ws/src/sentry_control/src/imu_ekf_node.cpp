// =============================================================================
//  imu_ekf —— 姿态解算
//
//  迁移自 StandardRobotpp/application/IMU/IMU_solve.c 的 IMU_QuaternionEKF_Update()
//
//  为什么要搬到上位机：
//    C 板现在只把 BMI088 原始值直传上来（librmcs 的行为），
//    姿态解算必须在上位机做。好处是可以随时换算法、加磁力计、上更强的滤波，
//    不用重新烧固件。
//
//  状态向量 x = [q0 q1 q2 q3 bx by bz]^T
//    q  : 机体 -> 世界的姿态四元数
//    b  : 陀螺仪零偏 (rad/s)
//
//  观测量 z = 加速度计测得的重力方向（机体系）
//
//  BMI088 量程（由 librmcs C 板固件固定配置，见 firmware c_board app 的
//  accel.hpp / gyro.hpp）：
//    加速度计 ±6g      -> 32768/6 = 5461.33 LSB/g
//    陀螺仪   ±2000dps -> 32768/2000 = 16.384 LSB/(deg/s)
//  改量程的话要同时改固件和这里的参数。
// =============================================================================
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>

#include <rclcpp/rclcpp.hpp>

#include <sentry_control/tunable.hpp>

#include <sentry_msgs/msg/attitude.hpp>
#include <sentry_msgs/msg/imu_sample.hpp>

namespace sentry_control {

namespace {
constexpr double kG = 9.80665;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

// 初始姿态的"可信样本"门限：静止时 |a| 必须接近 1g（BMI088 零偏远小于 0.3g）。
// 详见 ImuEkf::update() 里的说明。
constexpr double kInitAccelToleranceG = 0.3;
// 万一一直等不到可信样本（比如车一直在动），最多等这么多帧就退回"用当前帧"，
// 免得永远不出姿态。按 250Hz 发帧算 ≈ 1s。
constexpr int kInitForceAfterSamples = 250;
}  // namespace

// -----------------------------------------------------------------------------
// 小矩阵工具（7x7 以内，直接展开，避免引 Eigen 头文件）
// -----------------------------------------------------------------------------
class ImuEkf {
public:
    static constexpr int kN = 7;

    struct Params {
        double accel_lsb_per_g = 32768.0 / 6.0;     // ±6g
        double gyro_lsb_per_dps = 32768.0 / 2000.0; // ±2000dps
        double accel_noise = 0.5;      // m/s^2，观测噪声（越大越不信加速度计）
        double gyro_noise = 0.005;     // rad/s，陀螺噪声
        double bias_noise = 1e-5;      // 零偏游走
        double gyro_bias_yaw_init = 0.0; // 已知的 yaw 零飘，作为初值（对应 __GYRO_BIAS_YAW）
        double accel_gate = 1.0;       // 加速度计模长容差（g），超出则该帧不用（防剧烈运动）
    };

    void set_params(const Params& p) { p_ = p; }
    [[nodiscard]] const Params& params() const { return p_; }

    void reset() {
        x_.fill(0.0);
        x_[0] = 1.0;
        // 状态 x = [q0,q1,q2,q3,bx,by,bz]，yaw 是绕 z 轴 → bz 在 index 6
        // （原来写成 x_[5] 是 pitch 轴，等于把 yaw 零飘加到了 pitch 上）
        x_[6] = p_.gyro_bias_yaw_init;
        for (auto& row : P_)
            row.fill(0.0);
        for (int i = 0; i < kN; ++i)
            P_[i][i] = 1.0;
        initialized_ = false;
    }

    // 用一帧原始 IMU 数据更新
    void update(const std::array<int16_t, 3>& accel_raw,
                const std::array<int16_t, 3>& gyro_raw,
                double dt) {
        // --- 转成 SI ---
        std::array<double, 3> accel{};
        std::array<double, 3> gyro{};
        for (int i = 0; i < 3; ++i) {
            accel[i] = static_cast<double>(accel_raw[i]) / p_.accel_lsb_per_g * kG;
            gyro[i] = static_cast<double>(gyro_raw[i]) / p_.gyro_lsb_per_dps * kDegToRad;
        }

        // 第一次收到数据时用加速度计初始化姿态，避免从任意初值慢慢收敛。
        //
        // ⚠️ 但**不能见到第一帧就信**：BMI088 刚上电/温度未稳时数据可能离谱
        //   （偏置、甚至整帧 0）。用一帧脏数据定下的姿态会被下游当成零位
        //   （云台 INIT 就是拿 attitude 锁 yaw/pitch 零点的），而 EKF 之后纠正的
        //   只是自己，下游那个零点不会跟着变。
        //   所以：先要求加速度模长接近 1g（静止）才初始化；实在等不到（车一直在动）
        //   就等满 kInitForceAfterSamples 帧后退回用当前帧，保证不会一直不出姿态。
        if (!initialized_) {
            const double n = std::sqrt(accel[0] * accel[0] + accel[1] * accel[1] +
                                       accel[2] * accel[2]);
            const bool plausible = std::isfinite(n) && n > 1e-3 &&
                                   std::abs(n - kG) <= kInitAccelToleranceG * kG;
            if (!plausible && ++init_defer_count_ < kInitForceAfterSamples)
                return;
            // init_from_accel 失败（比如全 0 向量）就保持未初始化，下一帧再来
            initialized_ = init_from_accel(accel);
            return;
        }

        if (dt <= 0.0 || !std::isfinite(dt) || dt > 0.5)
            dt = 1.0 / 1000.0;
        dt_ = dt;

        predict(gyro, dt);
        correct(accel);
    }

    [[nodiscard]] std::array<double, 4> quaternion() const {
        return {x_[0], x_[1], x_[2], x_[3]};
    }
    [[nodiscard]] std::array<double, 3> gyro_bias() const {
        return {x_[4], x_[5], x_[6]};
    }
    // EKF 是否已经拿到可信的初始姿态（未初始化时上游不应该发布欧拉角）
    [[nodiscard]] bool initialized() const { return initialized_; }

    // 四元数 -> ZYX 欧拉角 (yaw, pitch, roll)
    [[nodiscard]] std::array<double, 3> euler() const {
        const double q0 = x_[0], q1 = x_[1], q2 = x_[2], q3 = x_[3];

        const double yaw = std::atan2(2.0 * (q0 * q3 + q1 * q2),
                                      1.0 - 2.0 * (q2 * q2 + q3 * q3));
        double sinp = 2.0 * (q0 * q2 - q3 * q1);
        sinp = std::clamp(sinp, -1.0, 1.0);
        const double pitch = std::asin(sinp);
        const double roll = std::atan2(2.0 * (q0 * q1 + q2 * q3),
                                       1.0 - 2.0 * (q1 * q1 + q2 * q2));
        return {yaw, pitch, roll};
    }

private:
    using MatN = std::array<std::array<double, kN>, kN>;

    // 用重力方向构造一个 roll/pitch 已知、yaw=0 的姿态。
    // 返回 false 表示这帧没法定姿（模长 0 / 非法），调用方应保持"未初始化"。
    bool init_from_accel(const std::array<double, 3>& a) {
        const double n = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
        if (!(n > 1e-6) || !std::isfinite(n))
            return false;
        const double ax = a[0] / n, ay = a[1] / n, az = a[2] / n;

        // 机体 z 轴在静止时应指向 -g 方向；这里按"加速度计测的是比力"的常用约定
        const double roll = std::atan2(ay, az);
        const double pitch = std::atan2(-ax, std::sqrt(ay * ay + az * az));

        const double cr = std::cos(roll * 0.5), sr = std::sin(roll * 0.5);
        const double cp = std::cos(pitch * 0.5), sp = std::sin(pitch * 0.5);
        // yaw = 0
        x_[0] = cr * cp;
        x_[1] = sr * cp;
        x_[2] = cr * sp;
        x_[3] = -sr * sp;
        return true;
    }

    void predict(const std::array<double, 3>& gyro, double dt) {
        // 去掉估计出的零偏
        const double wx = gyro[0] - x_[4];
        const double wy = gyro[1] - x_[5];
        const double wz = gyro[2] - x_[6];

        // --- 状态传播：四元数积分 ---
        const double q0 = x_[0], q1 = x_[1], q2 = x_[2], q3 = x_[3];
        const double half = 0.5 * dt;
        x_[0] += half * (-q1 * wx - q2 * wy - q3 * wz);
        x_[1] += half * ( q0 * wx + q2 * wz - q3 * wy);
        x_[2] += half * ( q0 * wy - q1 * wz + q3 * wx);
        x_[3] += half * ( q0 * wz + q1 * wy - q2 * wx);
        normalize_quaternion();

        // --- 状态转移雅可比 F ---
        MatN F{};
        for (int i = 0; i < kN; ++i)
            F[i][i] = 1.0;

        // dq/dt 对 q 的偏导
        F[0][1] = -half * wx;  F[0][2] = -half * wy;  F[0][3] = -half * wz;
        F[1][0] =  half * wx;  F[1][2] =  half * wz;  F[1][3] = -half * wy;
        F[2][0] =  half * wy;  F[2][1] = -half * wz;  F[2][3] =  half * wx;
        F[3][0] =  half * wz;  F[3][1] =  half * wy;  F[3][2] = -half * wx;

        // dq/dt 对零偏的偏导（近似：只取对角的 q 项）
        F[0][4] =  half * q1;  F[0][5] =  half * q2;  F[0][6] =  half * q3;
        F[1][4] = -half * q0;  F[1][5] =  half * q3;  F[1][6] = -half * q2;
        F[2][4] = -half * q3;  F[2][5] = -half * q0;  F[2][6] =  half * q1;
        F[3][4] =  half * q2;  F[3][5] = -half * q1;  F[3][6] = -half * q0;

        // --- P = F P F^T + Q ---
        MatN FP{};
        for (int i = 0; i < kN; ++i)
            for (int j = 0; j < kN; ++j) {
                double s = 0.0;
                for (int k = 0; k < kN; ++k)
                    s += F[i][k] * P_[k][j];
                FP[i][j] = s;
            }

        MatN Pnew{};
        for (int i = 0; i < kN; ++i)
            for (int j = 0; j < kN; ++j) {
                double s = 0.0;
                for (int k = 0; k < kN; ++k)
                    s += FP[i][k] * F[j][k];
                Pnew[i][j] = s;
            }

        const double q_gyro = p_.gyro_noise * p_.gyro_noise * dt * dt;
        const double q_bias = p_.bias_noise * p_.bias_noise * dt;
        for (int i = 0; i < 4; ++i)
            Pnew[i][i] += q_gyro;
        for (int i = 4; i < kN; ++i)
            Pnew[i][i] += q_bias;

        P_ = Pnew;
    }

    void correct(const std::array<double, 3>& accel) {
        const double n = std::sqrt(accel[0] * accel[0] + accel[1] * accel[1] +
                                   accel[2] * accel[2]);
        if (n < 1e-3)
            return;

        // 模长门限：剧烈运动时加速度计不只是重力，跳过该帧
        if (std::abs(n - kG) > p_.accel_gate * kG)
            return;

        const double ax = accel[0], ay = accel[1], az = accel[2];

        // 观测：机体 z 轴方向应为重力反方向（这里用标准重力观测模型）
        const double q0 = x_[0], q1 = x_[1], q2 = x_[2], q3 = x_[3];

        // 预测的重力方向（机体系）
        const double gx = 2.0 * (q1 * q3 - q0 * q2);
        const double gy = 2.0 * (q0 * q1 + q2 * q3);
        const double gz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        // 残差 r = 归一化加速度 - 预测方向
        const double r0 = ax / n - gx;
        const double r1 = ay / n - gy;
        const double r2 = az / n - gz;

        // 观测雅可比 H (3x7)，只对四元数部分非零
        MatN H{};
        H[0][0] = -2.0 * q2;  H[0][1] =  2.0 * q3;  H[0][2] = -2.0 * q0;  H[0][3] =  2.0 * q1;
        H[1][0] =  2.0 * q1;  H[1][1] =  2.0 * q0;  H[1][2] =  2.0 * q3;  H[1][3] =  2.0 * q2;
        H[2][0] =  2.0 * q0;  H[2][1] = -2.0 * q1;  H[2][2] = -2.0 * q2;  H[2][3] =  2.0 * q3;

        // S = H P H^T + R  (3x3)
        double S[3][3]{};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) {
                double s = 0.0;
                for (int a = 0; a < kN; ++a)
                    for (int b = 0; b < kN; ++b)
                        s += H[i][a] * P_[a][b] * H[j][b];
                S[i][j] = s;
            }
        const double rvar = p_.accel_noise * p_.accel_noise;
        for (int i = 0; i < 3; ++i)
            S[i][i] += rvar;

        // 3x3 求逆
        double Sinv[3][3]{};
        const double det = S[0][0] * (S[1][1] * S[2][2] - S[1][2] * S[2][1])
                         - S[0][1] * (S[1][0] * S[2][2] - S[1][2] * S[2][0])
                         + S[0][2] * (S[1][0] * S[2][1] - S[1][1] * S[2][0]);
        if (std::abs(det) < 1e-12)
            return;
        const double inv_det = 1.0 / det;
        Sinv[0][0] =  (S[1][1] * S[2][2] - S[1][2] * S[2][1]) * inv_det;
        Sinv[0][1] = -(S[0][1] * S[2][2] - S[0][2] * S[2][1]) * inv_det;
        Sinv[0][2] =  (S[0][1] * S[1][2] - S[0][2] * S[1][1]) * inv_det;
        Sinv[1][0] = -(S[1][0] * S[2][2] - S[1][2] * S[2][0]) * inv_det;
        Sinv[1][1] =  (S[0][0] * S[2][2] - S[0][2] * S[2][0]) * inv_det;
        Sinv[1][2] = -(S[0][0] * S[1][2] - S[0][2] * S[1][0]) * inv_det;
        Sinv[2][0] =  (S[1][0] * S[2][1] - S[1][1] * S[2][0]) * inv_det;
        Sinv[2][1] = -(S[0][0] * S[2][1] - S[0][1] * S[2][0]) * inv_det;
        Sinv[2][2] =  (S[0][0] * S[1][1] - S[0][1] * S[1][0]) * inv_det;

        // K = (P H^T) * S^-1   (7x3)
        double K[kN][3]{};
        double PHt[kN][3]{};
        for (int i = 0; i < kN; ++i)
            for (int j = 0; j < 3; ++j) {
                double s = 0.0;
                for (int a = 0; a < kN; ++a)
                    s += P_[i][a] * H[j][a];
                PHt[i][j] = s;
            }
        for (int i = 0; i < kN; ++i)
            for (int j = 0; j < 3; ++j) {
                double s = 0.0;
                for (int a = 0; a < 3; ++a)
                    s += PHt[i][a] * Sinv[a][j];
                K[i][j] = s;
            }

        // x += K r
        const double r[3]{r0, r1, r2};
        for (int i = 0; i < kN; ++i) {
            double s = 0.0;
            for (int j = 0; j < 3; ++j)
                s += K[i][j] * r[j];
            x_[i] += s;
        }
        normalize_quaternion();

        // P = (I - K H) P
        MatN KH{};
        for (int i = 0; i < kN; ++i)
            for (int j = 0; j < kN; ++j) {
                double s = 0.0;
                for (int a = 0; a < 3; ++a)
                    s += K[i][a] * H[a][j];
                KH[i][j] = s;
            }
        MatN Pnew{};
        for (int i = 0; i < kN; ++i)
            for (int j = 0; j < kN; ++j) {
                double s = 0.0;
                for (int a = 0; a < kN; ++a) {
                    const double ikh = (i == a ? 1.0 : 0.0) - KH[i][a];
                    s += ikh * P_[a][j];
                }
                Pnew[i][j] = s;
            }
        // 对称化，抑制数值漂移
        for (int i = 0; i < kN; ++i)
            for (int j = i + 1; j < kN; ++j) {
                const double v = 0.5 * (Pnew[i][j] + Pnew[j][i]);
                Pnew[i][j] = Pnew[j][i] = v;
            }
        P_ = Pnew;
    }

    void normalize_quaternion() {
        const double n = std::sqrt(x_[0] * x_[0] + x_[1] * x_[1] + x_[2] * x_[2] +
                                   x_[3] * x_[3]);
        if (n < 1e-9)
            return;
        for (int i = 0; i < 4; ++i)
            x_[i] /= n;
    }

    Params p_{};
    std::array<double, kN> x_{};
    MatN P_{};
    double dt_ = 0.001;
    bool initialized_ = false;
    int init_defer_count_ = 0;   // 为等静止样本而推迟初始化的帧数
};

// =============================================================================
//  节点
// =============================================================================
class ImuEkfNode : public rclcpp::Node {
public:
    ImuEkfNode() : Node("imu_ekf") {
        ImuEkf::Params p;
        p.accel_lsb_per_g = declare_parameter("accel_lsb_per_g", p.accel_lsb_per_g);
        p.gyro_lsb_per_dps = declare_parameter("gyro_lsb_per_dps", p.gyro_lsb_per_dps);
        p.accel_noise = declare_parameter("accel_noise", p.accel_noise);
        p.gyro_noise = declare_parameter("gyro_noise", p.gyro_noise);
        p.bias_noise = declare_parameter("bias_noise", p.bias_noise);
        p.gyro_bias_yaw_init = declare_parameter("gyro_bias_yaw", 0.0);
        p.accel_gate = declare_parameter("accel_gate", p.accel_gate);
        ekf_.set_params(p);
        ekf_.reset();

        // 参数热更新
        params_.on("gyro_bias_yaw", [this](const rclcpp::Parameter& p) {
            auto q = ekf_.params();
            q.gyro_bias_yaw_init = p.as_double();
            ekf_.set_params(q);
            RCLCPP_INFO(get_logger(), "[tuner] yaw 零飘初值 -> %.9f", q.gyro_bias_yaw_init);
        });
        params_.on("accel_noise", [this](const rclcpp::Parameter& p) {
            auto q = ekf_.params();
            q.accel_noise = p.as_double();
            ekf_.set_params(q);
        });
        params_.on("accel_gate", [this](const rclcpp::Parameter& p) {
            auto q = ekf_.params();
            q.accel_gate = p.as_double();
            ekf_.set_params(q);
        });
        params_.install();

        attitude_pub_ = create_publisher<sentry_msgs::msg::Attitude>(
            "/sentry/attitude", rclcpp::SensorDataQoS());

        imu_sub_ = create_subscription<sentry_msgs::msg::ImuSample>(
            "/sentry/imu", rclcpp::SensorDataQoS(),
            [this](sentry_msgs::msg::ImuSample::SharedPtr msg) { on_imu(*msg); });

        RCLCPP_INFO(get_logger(), "imu_ekf 就绪（BMI088 ±6g / ±2000dps）");
    }

private:
    void on_imu(const sentry_msgs::msg::ImuSample& m) {
        // 用 C 板陀螺仪时间戳做积分 dt；回退到主机时钟只在板端时间戳不可用时。
        // 这是硬件同步的第一半：EKF 姿态的时间轴必须和曝光触发时间戳同一时钟。
        const auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - last_time_).count();
        last_time_ = now;
        if (m.gyro_timestamp_quarter_us != 0 && last_gyro_timestamp_quarter_us_ != 0) {
            const auto raw_dt = m.gyro_timestamp_quarter_us - last_gyro_timestamp_quarter_us_;
            const auto signed_dt = static_cast<std::int32_t>(raw_dt);
            const double board_dt = static_cast<double>(signed_dt) * 0.25e-6;
            if (std::isfinite(board_dt) && board_dt > 0.0 && board_dt < 0.1)
                dt = board_dt;
        }
        last_gyro_timestamp_quarter_us_ = m.gyro_timestamp_quarter_us;

        const std::array<int16_t, 3> raw_accel{
            m.accel_raw[0], m.accel_raw[1], m.accel_raw[2]};
        const std::array<int16_t, 3> raw_gyro{
            m.gyro_raw[0], m.gyro_raw[1], m.gyro_raw[2]};

        // 与 StandardRobotpp 的 BMI088_BOARD_INSTALL_SPIN_MATRIX 保持一致：
        //     body_x =  raw_y
        //     body_y = -raw_x
        //     body_z =  raw_z
        // librmcs 固件上报的是 BMI088 原始轴；缺这一步会把 roll 轴当 pitch 轴，
        // 云台速度内环立刻变成正反馈。
        const std::array<int16_t, 3> accel{
            raw_accel[1],
            static_cast<int16_t>(-static_cast<int32_t>(raw_accel[0])),
            raw_accel[2]};
        const std::array<int16_t, 3> gyro{
            raw_gyro[1],
            static_cast<int16_t>(-static_cast<int32_t>(raw_gyro[0])),
            raw_gyro[2]};

        ekf_.update(accel, gyro, dt);

        // ⚠️ 没完成初始化就**不要发布**：四元数还是默认的 (1,0,0,0)
        //    → 欧拉角 = (0,0,0)，看起来完全正常，但那是假的。
        //    下游（云台 INIT）会把它当成机械零位锁下来，之后 EKF 收敛了，
        //    下游的零点却不会跟着变 —— 表现为"上电后云台角度整体偏一个角"。
        //    所以这里宁可"不发"（下游等超时会进安全态），也不发假数据。
        if (!ekf_.initialized()) {
            ++not_ready_frames_;
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "IMU 尚未完成初始化（等加速度接近 1g 的静止样本），"
                                 "暂不发布 /sentry/attitude（已跳过 %llu 帧）",
                                 static_cast<unsigned long long>(not_ready_frames_));
            return;
        }

        const auto e = ekf_.euler();
        const auto b = ekf_.gyro_bias();

        sentry_msgs::msg::Attitude out;
        const auto stamp_ns = static_cast<std::uint64_t>(m.gyro_timestamp_quarter_us) * 250ULL;
        out.header.stamp.sec = static_cast<std::int32_t>(stamp_ns / 1'000'000'000ULL);
        out.header.stamp.nanosec = static_cast<std::uint32_t>(stamp_ns % 1'000'000'000ULL);
        out.gyro_timestamp_quarter_us = m.gyro_timestamp_quarter_us;
        out.yaw = static_cast<float>(e[0]);
        out.pitch = static_cast<float>(e[1]);
        out.roll = static_cast<float>(e[2]);
        out.gyro_bias_yaw = static_cast<float>(b[2]);
        // BMI088 温度：寄存器 16 位里的**高 11 位**才是温度，0.125°C/LSB，偏移 +23°C。
        // 对照 StandardRobotpp 的 BMI088driver：
        //     raw_temp = (rx_buf[0] << 3) | (rx_buf[1] >> 5);   // 取高 11 位
        //     if (raw_temp > 1023) raw_temp -= 2048;            // 11 位符号扩展
        //     T = raw_temp * BMI088_TEMP_FACTOR(0.125f) + BMI088_TEMP_OFFSET(23.0f)
        // 之前直接 raw * 0.125 会算出 464°C 这种离谱值。
        if (m.temperature_valid) {
            int32_t t = static_cast<int32_t>(m.temperature_raw) >> 5;
            if (t > 1023)
                t -= 2048;
            out.temperature = static_cast<float>(t) * 0.125f + 23.0f;
        } else {
            out.temperature = std::numeric_limits<float>::quiet_NaN();
        }

        // 机体系角速度（去掉零偏）
        out.yaw_vel = static_cast<float>(static_cast<double>(gyro[2]) /
                                          (32768.0 / 2000.0) * 3.14159265358979 / 180.0 - b[2]);
        out.pitch_vel = static_cast<float>(static_cast<double>(gyro[1]) /
                                            (32768.0 / 2000.0) * 3.14159265358979 / 180.0 - b[1]);
        out.roll_vel = static_cast<float>(static_cast<double>(gyro[0]) /
                                           (32768.0 / 2000.0) * 3.14159265358979 / 180.0 - b[0]);

        for (size_t i = 0; i < 3; ++i) {
            out.accel[i] = static_cast<float>(static_cast<double>(accel[i]) /
                                               (32768.0 / 6.0) * 9.80665);
            out.gyro[i] = static_cast<float>(static_cast<double>(gyro[i]) /
                                              (32768.0 / 2000.0) * 3.14159265358979 / 180.0);
        }

        attitude_pub_->publish(out);
    }

    rclcpp::Time now_rclcpp() { return this->now(); }

    ImuEkf ekf_;
    ParamBridge params_{this};
    std::chrono::steady_clock::time_point last_time_{std::chrono::steady_clock::now()};
    uint32_t last_gyro_timestamp_quarter_us_ = 0;
    uint64_t not_ready_frames_ = 0;
    rclcpp::Publisher<sentry_msgs::msg::Attitude>::SharedPtr attitude_pub_;
    rclcpp::Subscription<sentry_msgs::msg::ImuSample>::SharedPtr imu_sub_;
};

}  // namespace sentry_control

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<sentry_control::ImuEkfNode>());
    rclcpp::shutdown();
    return 0;
}
