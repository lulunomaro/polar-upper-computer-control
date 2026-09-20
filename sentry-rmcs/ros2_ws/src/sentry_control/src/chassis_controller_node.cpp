// =============================================================================
//  chassis_controller —— 全向轮底盘控制
//
//  迁移自 StandardRobotpp：
//    application/chassis/chassis_omni.c        （运动学 + 速度环 + 小陀螺）
//    application/chassis/chassis_power_control.c（功率限制）
//
//  逆运动学公式逐字抄自实车 ChassisConsole()，见 include/sentry_control/omni.hpp
//
//  输入：/sentry/motors  /sentry/remote_control  /sentry/attitude  /sentry/command
//  输出：/sentry/chassis/motor_commands（CAN1，M3508 ID 1..4，原始电流）
//        /sentry/chassis/state
// =============================================================================
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <sentry_control/omni.hpp>
#include <sentry_control/pid.hpp>
#include <sentry_control/tunable.hpp>
#include <sentry_msgs/msg/attitude.hpp>
#include <sentry_msgs/msg/chassis_state.hpp>
#include <sentry_msgs/msg/dji_motor_state_array.hpp>
#include <sentry_msgs/msg/gimbal_state.hpp>
#include <sentry_msgs/msg/motor_command_array.hpp>
#include <sentry_msgs/msg/remote_control.hpp>
#include <sentry_msgs/msg/sentry_command.hpp>

namespace sentry_control {

using namespace std::chrono_literals;

// M3508 电机端转矩常数 (N·m/A)
inline constexpr double kM3508TorqueConstant = 0.3 * 187.0 / 3591.0;

class ChassisControllerNode : public rclcpp::Node {
public:
    ChassisControllerNode() : Node("chassis_controller") {
        // ---- 几何 ----
        geom_.wheel_radius = declare_parameter("wheel_radius", 0.08);
        geom_.wheel_center_distance = declare_parameter("wheel_center_distance", 0.295);
        geom_.reduction_ratio = declare_parameter("reduction_ratio", 14.0);

        // ---- 遥控器映射（照抄 robot_param_sentineil.h）----
        rc_deadband_ = declare_parameter("rc_deadband", 20.0);
        rc_max_range_ = declare_parameter("rc_max_range", 660.0);
        rc_max_speed_ = declare_parameter("rc_max_speed", 3.0);
        rc_max_velocity_ = declare_parameter("rc_max_velocity", 2.0);

        // ---- PID 增益：声明 + 注册热更新 ----
        auto declare_gains = [this](const std::string& p, double kp, double ki, double kd,
                                    double max_out, double max_iout) {
            Pid::Gains g;
            g.kp = declare_parameter(p + "_kp", kp);
            g.ki = declare_parameter(p + "_ki", ki);
            g.kd = declare_parameter(p + "_kd", kd);
            g.max_out = declare_parameter(p + "_max_out", max_out);
            g.max_iout = declare_parameter(p + "_max_iout", max_iout);
            g.d_cutoff_hz = declare_parameter(p + "_d_cutoff_hz", 100.0);
            return g;
        };

        // 注意：rclcpp 的 on_set_parameters_callback 在**写入之前**调用，
        // 所以在回调里 get_parameter() 拿到的还是旧值。
        // 必须直接用回调带进来的 p 更新本地缓存，再整体应用。
        wheel_gains_ = declare_gains("wheel_vel", 0.74756, 3.7378e-5, 3.7378e-4, 4.2718, 0.26699);
        for (auto& p : wheel_pid_) {
            p.set_gains(wheel_gains_);
            p.reset();
        }
        bind_gain("wheel_vel_kp", &wheel_gains_.kp, [this] { apply_wheel_gains(); });
        bind_gain("wheel_vel_ki", &wheel_gains_.ki, [this] { apply_wheel_gains(); });
        bind_gain("wheel_vel_kd", &wheel_gains_.kd, [this] { apply_wheel_gains(); });
        bind_gain("wheel_vel_max_out", &wheel_gains_.max_out, [this] { apply_wheel_gains(); });
        bind_gain("wheel_vel_max_iout", &wheel_gains_.max_iout, [this] { apply_wheel_gains(); });

        follow_gains_ = declare_gains("follow", 7.0, 0.01, 0.3, 15.0, 0.0);
        follow_pid_.set_gains(follow_gains_);
        bind_gain("follow_kp", &follow_gains_.kp, [this] { apply_follow_gains(); });
        bind_gain("follow_ki", &follow_gains_.ki, [this] { apply_follow_gains(); });
        bind_gain("follow_kd", &follow_gains_.kd, [this] { apply_follow_gains(); });
        bind_gain("follow_max_out", &follow_gains_.max_out, [this] { apply_follow_gains(); });
        bind_gain("follow_max_iout", &follow_gains_.max_iout, [this] { apply_follow_gains(); });

        // 运行时可调标量
        params_.on("spin_velocity", [this](const rclcpp::Parameter& p) {
            spin_velocity_ = p.as_double();
        });
        params_.on("power_limit", [this](const rclcpp::Parameter& p) {
            power_limit_ = p.as_double();
        });
        params_.on("rc_max_speed", [this](const rclcpp::Parameter& p) {
            rc_max_speed_ = p.as_double();
        });
        params_.on("rc_deadband", [this](const rclcpp::Parameter& p) {
            rc_deadband_ = p.as_double();
        });

        // ---- 小陀螺 ----
        spin_velocity_ = declare_parameter("spin_velocity", 6.0);
        max_wheel_torque_ = declare_parameter("max_wheel_torque", 4.374);
        command_timeout_sec_ = declare_parameter("command_timeout_sec", 0.3);   // 上游崩溃后的接管超时

        // ---- 功率限制（模型参数来自 chassis_power_control.c 的标定）----
        power_limit_ = declare_parameter("power_limit", 45.0);
        power_k1_ = declare_parameter("power_k1", 2.95858e-01);
        power_k2_ = declare_parameter("power_k2", 3.08219e-03);
        power_no_load_ = declare_parameter("power_no_load", 11.37);
        power_mess_ = declare_parameter("power_mess", 22.0);
        power_enable_ = declare_parameter("power_enable", true);

        control_rate_ = declare_parameter("control_rate", 500.0);
        wheel_ids_ = declare_parameter<std::vector<int64_t>>("wheel_ids", {1, 2, 3, 4});
        chassis_can_ = declare_parameter("can_bus", 1);

        // ---- ROS 接口 ----
        cmd_pub_ = create_publisher<sentry_msgs::msg::MotorCommandArray>(
            "/sentry/chassis/motor_commands", rclcpp::QoS(10));
        state_pub_ = create_publisher<sentry_msgs::msg::ChassisState>(
            "/sentry/chassis/state", rclcpp::SensorDataQoS());

        motor_sub_ = create_subscription<sentry_msgs::msg::DjiMotorStateArray>(
            "/sentry/motors", rclcpp::SensorDataQoS(),
            [this](sentry_msgs::msg::DjiMotorStateArray::SharedPtr m) { on_motors(*m); });
        rc_sub_ = create_subscription<sentry_msgs::msg::RemoteControl>(
            "/sentry/remote_control", rclcpp::SensorDataQoS(),
            [this](sentry_msgs::msg::RemoteControl::SharedPtr m) { rc_ = *m; rc_stamp_ = now(); });
        attitude_sub_ = create_subscription<sentry_msgs::msg::Attitude>(
            "/sentry/attitude", rclcpp::SensorDataQoS(),
            [this](sentry_msgs::msg::Attitude::SharedPtr m) { attitude_ = *m; });
        command_sub_ = create_subscription<sentry_msgs::msg::SentryCommand>(
            "/sentry/command", rclcpp::QoS(10),
            [this](sentry_msgs::msg::SentryCommand::SharedPtr m) {
                command_ = *m;
                command_stamp_ = now();
                // 非有限值一律视为无效（Inf 被 clamp 后会变成满量程输出，非常危险）。
                // ⚠️ 底盘这边"置 0"本身是安全的（等价于停车），但还不够：
                //    如果只是置 0 而不取消接管，操作手会以为还能遥控、车却不动。
                //    所以直接取消接管，让状态机回落到遥控器/小陀螺。
                if (!std::isfinite(command_.vx) || !std::isfinite(command_.vy) ||
                    !std::isfinite(command_.wz)) {
                    command_.vx = 0.0f;
                    command_.vy = 0.0f;
                    command_.wz = 0.0f;
                    command_.take_over = false;
                }
                // ⚠️ 云台角**不能**在订阅里"修"成 0：0 rad 是合法角度，
                //    把 NaN 改成 0 等于命令云台转向正前方。
                //    置 gimbal_valid=false 让 gimbal_controller 退回搜索。
                if (!std::isfinite(command_.gimbal_yaw) ||
                    !std::isfinite(command_.gimbal_pitch)) {
                    command_.gimbal_valid = false;
                }
            });

        // 云台相对底盘的角度。原 C 里是 GetGimbalDeltaYawMid()
        // = yaw 编码器 - GIMBAL_DIRECT_YAW_MID，新体系由 gimbal_controller 发布。
        gimbal_sub_ = create_subscription<sentry_msgs::msg::GimbalState>(
            "/sentry/gimbal/state", rclcpp::SensorDataQoS(),
            [this](sentry_msgs::msg::GimbalState::SharedPtr m) {
                gimbal_yaw_ = m->yaw;
                gimbal_state_stamp_ = now();
            });

        timer_ = create_wall_timer(
            std::chrono::duration<double>(1.0 / control_rate_), [this] { control_loop(); });

        tuner_.init(this, "chassis");
        params_.install();

        last_time_ = std::chrono::steady_clock::now();
        RCLCPP_INFO(get_logger(), "chassis_controller 就绪：%.0f Hz，功率限制 %.1f W",
                    control_rate_, power_limit_);
        RCLCPP_INFO(get_logger(),
                    "支持热更新： ros2 param set /chassis_controller wheel_vel_kp <值>");
    }

private:
    // -------------------------------------------------------------------------
    void on_motors(const sentry_msgs::msg::DjiMotorStateArray& msg) {
        for (const auto& m : msg.motors) {
            if (m.can_bus != chassis_can_)
                continue;
            for (size_t i = 0; i < wheel_ids_.size(); ++i) {
                // ⚠️ 必须同时校验 motor_type：CAN2 上 GM6020 id1/2 与 M3508 id1/2
                //    的 ID 重复，只按 ID 过滤会被后出现的同 ID 电机覆盖。
                if (m.motor_type == sentry_msgs::msg::DjiMotorState::TYPE_M3508 &&
                    m.motor_id == static_cast<uint8_t>(wheel_ids_[i])) {
                    // NaN = 反馈无效（RMCS 约定）。不只看 online，
                    // 这样即使上游忘了置 online，NaN 也会挡住闭环。
                    const bool ok = m.online && !std::isnan(m.velocity);
                    wheel_fdb_[i] = ok ? m.velocity : 0.0;   // 输出端 rad/s
                    wheel_valid_[i] = ok;
                }
            }
        }
    }

    static double deadline(double v, double d) {
        return (v > d || v < -d) ? v : 0.0;
    }

    bool rc_online() const {
        if (!rc_.online)
            return false;
        const auto age = (now() - rc_stamp_).seconds();
        return age < 0.3;
    }

    // -------------------------------------------------------------------------
    void control_loop() {
        const auto t = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(t - last_time_).count();
        last_time_ = t;
        if (dt <= 0.0 || dt > 0.5)
            dt = 1.0 / control_rate_;

        sentry_msgs::msg::ChassisState st;
        st.header.stamp = now();

        // ---- 1. 取目标速度 ----
        double ref_vx = 0.0, ref_vy = 0.0, ref_wz = 0.0;
        uint8_t mode = sentry_msgs::msg::ChassisState::MODE_IDLE;

        // ⚠️ 必须判 command 的新鲜度。
        //    上游（自瞄/导航/决策）崩溃或卡死时，take_over / vx / fire 会保持最后值，
        //    底盘会以最后速度一直开下去。超时就当作"没有接管"。
        const bool command_fresh =
            command_.take_over && (now() - command_stamp_).seconds() < command_timeout_sec_;

        if (command_fresh && rc_online()) {
            // 上位机接管（自瞄 / 导航 / 决策给的整车指令）
            ref_vx = command_.vx;
            ref_vy = command_.vy;
            ref_wz = command_.wz;
            mode = sentry_msgs::msg::ChassisState::MODE_AUTO;
        } else if (rc_online()) {
            const double vx_raw = deadline(rc_.ch[3], rc_deadband_);
            const double vy_raw = deadline(-rc_.ch[2], rc_deadband_);
            const double wz_raw = deadline(-rc_.ch[0], rc_deadband_);

            ref_vx = vx_raw / rc_max_range_ * rc_max_speed_;
            ref_vy = vy_raw / rc_max_range_ * rc_max_speed_;
            ref_wz = wz_raw / rc_max_range_ * rc_max_velocity_;
            mode = sentry_msgs::msg::ChassisState::MODE_RC;

            // [上] 小陀螺
            if (rc_.s[1] == 1) {
                ref_wz = spin_velocity_;
                spin_flag_ = true;
                mode = sentry_msgs::msg::ChassisState::MODE_SPIN;
            } else {
                spin_flag_ = false;
            }
        } else {
            mode = sentry_msgs::msg::ChassisState::MODE_ERROR;
        }

        // ---- 2. 云台相对角（车体系旋转，让底盘"跟着云台走"）----
        if (mode == sentry_msgs::msg::ChassisState::MODE_RC ||
            mode == sentry_msgs::msg::ChassisState::MODE_SPIN) {
            // ⚠️ yaw_delta 就是**云台相对底盘的夹角**，纯编码器量。
            //
            // C 的实现（gimbal_yaw_pitch_direct.c:78-81）：
            //   GetGimbalDeltaYawMid() = constrain(yaw.fdb.pos - GIMBAL_DIRECT_YAW_MID)
            // —— 没有任何 IMU 项，chassis_omni.c:137 就是这么用的。
            //
            // 这里原来多减了一个 attitude_.yaw（EKF 积分出来的绝对航向，会漂移），
            // 会让底盘跟随环把"航向 = 云台相对角"当目标，持续自转。
            // gimbal_yaw_ 来自 /sentry/gimbal/state 的 yaw，已经是相对中值角。
            const double yaw_delta = gimbal_yaw_;
            const double c = std::cos(yaw_delta), s = std::sin(yaw_delta);
            const double vx_r = ref_vx * c - ref_vy * s;
            const double vy_r = ref_vx * s + ref_vy * c;
            ref_vx = vx_r;
            ref_vy = vy_r;

            // ⚠️ 符号：原 C 是 PID_calc(pid, ref=0, set=yaw_delta)，
            // error = set - ref = +yaw_delta。
            // 若写成 calc(0.0, yaw_delta) 会得到 -yaw_delta，跟随环变成正反馈。
            if (mode == sentry_msgs::msg::ChassisState::MODE_RC && follow_enable_ &&
                (now() - gimbal_state_stamp_).seconds() < 0.3) {
                ref_wz += follow_pid_.calc_error(yaw_delta, dt);
            }
        }

        st.ref_vx = static_cast<float>(ref_vx);
        st.ref_vy = static_cast<float>(ref_vy);
        st.ref_wz = static_cast<float>(ref_wz);

        // ---- 3. 逆运动学 ----
        auto wheel_set = geom_.inverse(ref_vx, ref_vy, ref_wz);

        // ---- 3.5 调参注入（只在 tuner 指定该环时生效）----
        tuner_.check_watchdog();
        for (size_t i = 0; i < 4; ++i)
            wheel_set[i] = tuner_.value("chassis_wheel" + std::to_string(i), wheel_set[i]);

        // ---- 4. 速度环 ----
        std::array<double, 4> current{};
        for (size_t i = 0; i < 4; ++i) {
            if (!wheel_valid_[i]) {
                wheel_pid_[i].reset();
                current[i] = 0.0;
                continue;
            }
            current[i] = wheel_pid_[i].calc(wheel_set[i], wheel_fdb_[i], dt);
            tuner_.publish("chassis_wheel" + std::to_string(i),
                           wheel_set[i], wheel_fdb_[i], current[i]);
        }

        // ---- 5. 功率限制 ----
        double power = 0.0;
        if (power_enable_) {
            power = estimate_power(current, wheel_fdb_);
            st.power_measured = static_cast<float>(power);
            st.power_limit = static_cast<float>(power_limit_);
            if (power > power_limit_ && power > 1e-3) {
                const double scale = power_limit_ / power;
                for (auto& c : current)
                    c *= scale;
                RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 500,
                                      "功率限制触发: %.1f W -> scale %.3f", power, scale);
            }
        } else {
            st.power_limit = static_cast<float>(power_limit_);
        }

        // ---- 6. 下发 ----
        sentry_msgs::msg::MotorCommandArray out;
        out.header.stamp = now();
        for (size_t i = 0; i < 4; ++i) {
            sentry_msgs::msg::MotorCommand c;
            c.can_bus = static_cast<uint8_t>(chassis_can_);
            c.motor_type = sentry_msgs::msg::DjiMotorState::TYPE_M3508;
            c.motor_id = static_cast<uint8_t>(wheel_ids_[i]);
            // 反馈无效就发 NaN —— bridge 会把它变成 0 电流。
            c.control_torque = wheel_valid_[i]
                ? std::clamp(current[i], -max_wheel_torque_, max_wheel_torque_)
                : std::numeric_limits<double>::quiet_NaN();
            out.commands.push_back(c);
        }
        cmd_pub_->publish(out);

        // ---- 7. 状态上报 ----
        const auto fwd = geom_.forward(wheel_fdb_);
        st.vx = static_cast<float>(fwd[0]);
        st.vy = static_cast<float>(fwd[1]);
        st.wz = static_cast<float>(fwd[2]);
        for (size_t i = 0; i < 4; ++i)
            st.wheel_velocity[i] = static_cast<float>(wheel_fdb_[i]);
        st.spin = spin_flag_;
        st.mode = mode;
        state_pub_->publish(st);
    }

    // ---- 参数热更新 ----
    // 注意：rclcpp 的 on_set_parameters_callback 在**写入之前**调用，
    // 回调里 get_parameter() 拿到的还是旧值。所以直接把回调带进来的
    // 参数写进本地缓存，再整体 apply。
    void bind_gain(const std::string& name, double* field, std::function<void()> apply) {
        params_.on(name, [this, field, apply = std::move(apply)](const rclcpp::Parameter& p) {
            *field = p.as_double();
            apply();
        });
    }

    void apply_wheel_gains() {
        for (auto& p : wheel_pid_)
            p.set_gains(wheel_gains_);
        RCLCPP_INFO(get_logger(), "[tuner] 驱动轮增益 kp=%.3f ki=%.4f kd=%.4f (max_out=%.1f)",
                    wheel_gains_.kp, wheel_gains_.ki, wheel_gains_.kd, wheel_gains_.max_out);
    }

    void apply_follow_gains() {
        follow_pid_.set_gains(follow_gains_);
        RCLCPP_INFO(get_logger(), "[tuner] 跟随环增益 kp=%.3f ki=%.4f kd=%.3f",
                    follow_gains_.kp, follow_gains_.ki, follow_gains_.kd);
    }

    // 标准 RM 底盘功率模型：P = k1*|I|*|w| + k2*w^2 + 空载
    double estimate_power(const std::array<double, 4>& current,
                          const std::array<double, 4>& velocity) const {
        double total = 0.0;
        for (size_t i = 0; i < 4; ++i) {
            // 转矩(N·m) -> 电机电流(A)：
            //   torque = reduction_ratio * τ_const * I
            //   M3508 τ_const = 0.3 * 187 / 3591 = 0.0156228 N·m/A
            const double amps = current[i] / (geom_.reduction_ratio * kM3508TorqueConstant);
            const double w = velocity[i];
            total += power_k1_ * std::abs(amps) * std::abs(w)
                   + power_k2_ * w * w;
        }
        total += power_no_load_;
        return total;
    }

    // ---- 参数 ----
    OmniGeometry geom_{};
    double rc_deadband_ = 20.0, rc_max_range_ = 660.0;
    double rc_max_speed_ = 3.0, rc_max_velocity_ = 2.0;
    double spin_velocity_ = 6.0;
    double power_limit_ = 45.0, power_k1_ = 0.295858, power_k2_ = 0.00308219;
    double power_no_load_ = 11.37, power_mess_ = 22.0;
    double max_wheel_torque_ = 4.374;   // M3508 @14:1 输出端最大转矩 (N·m)
    double command_timeout_sec_ = 0.3;
    rclcpp::Time command_stamp_{0, 0, RCL_ROS_TIME};
    bool power_enable_ = true;
    bool follow_enable_ = true;
    double control_rate_ = 500.0;
    int64_t chassis_can_ = 1;
    std::vector<int64_t> wheel_ids_{1, 2, 3, 4};
    double gimbal_yaw_ = 0.0;
    rclcpp::Time gimbal_state_stamp_{0, 0, RCL_ROS_TIME};

    // ---- 状态 ----
    std::array<double, 4> wheel_fdb_{};
    std::array<bool, 4> wheel_valid_{};
    std::array<Pid, 4> wheel_pid_{};
    Pid follow_pid_;
    Pid::Gains wheel_gains_{}, follow_gains_{};
    ParamBridge params_{this};
    LoopTester tuner_;
    bool spin_flag_ = false;

    sentry_msgs::msg::RemoteControl rc_{};
    rclcpp::Time rc_stamp_{0, 0, RCL_ROS_TIME};
    sentry_msgs::msg::Attitude attitude_{};
    sentry_msgs::msg::SentryCommand command_{};

    std::chrono::steady_clock::time_point last_time_;

    rclcpp::Publisher<sentry_msgs::msg::MotorCommandArray>::SharedPtr cmd_pub_;
    rclcpp::Publisher<sentry_msgs::msg::ChassisState>::SharedPtr state_pub_;
    rclcpp::Subscription<sentry_msgs::msg::DjiMotorStateArray>::SharedPtr motor_sub_;
    rclcpp::Subscription<sentry_msgs::msg::RemoteControl>::SharedPtr rc_sub_;
    rclcpp::Subscription<sentry_msgs::msg::Attitude>::SharedPtr attitude_sub_;
    rclcpp::Subscription<sentry_msgs::msg::SentryCommand>::SharedPtr command_sub_;
    rclcpp::Subscription<sentry_msgs::msg::GimbalState>::SharedPtr gimbal_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace sentry_control

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<sentry_control::ChassisControllerNode>());
    rclcpp::shutdown();
    return 0;
}