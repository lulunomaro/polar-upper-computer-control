// =============================================================================
//  shoot_controller —— 摩擦轮 + 拨弹盘
//
//  迁移自 StandardRobotpp/application/shoot/shoot_fric_trigger.c
//
//  模式（对应原 ShootMode_e）：
//    SAFE        安全（下档）：摩擦轮停、拨弹停
//    LOAD_STOP   摩擦轮转、不拨弹（中档）
//    LOAD_READY  待发
//    LOAD_FIRE   连发（左拨杆上 + 开火键）
//    LOAD_SINGLE 单发
//
//  防堵转：拨弹盘转速低于阈值持续 BLOCK_TIME 后，反转 REVERSE_TIME 脱困
//          （时间/速度照抄实车调好的值：170ms / 110ms / -280）
//
//  热量：用裁判系统给的 shooter_heat，留 SHOOT_HEAT_REMAIN_VALUE 余量
//
//  电机：摩擦轮 M3508 × 2（CAN2 ID1/2），拨弹盘 M2006（CAN2 ID3）
// =============================================================================
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <limits>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include <sentry_control/pid.hpp>
#include <sentry_control/tunable.hpp>
#include <sentry_msgs/msg/dji_motor_state_array.hpp>
#include <sentry_msgs/msg/motor_command_array.hpp>
#include <sentry_msgs/msg/referee_status.hpp>
#include <sentry_msgs/msg/remote_control.hpp>
#include <sentry_msgs/msg/sentry_command.hpp>
#include <sentry_msgs/msg/shoot_state.hpp>

namespace sentry_control {

class ShootControllerNode : public rclcpp::Node {
public:
    ShootControllerNode() : Node("shoot_controller") {
        can_bus_ = declare_parameter("can_bus", 2);
        fric_l_id_ = declare_parameter("friction_l_id", 1);
        fric_r_id_ = declare_parameter("friction_r_id", 2);
        trigger_id_ = declare_parameter("trigger_id", 3);
        control_rate_ = declare_parameter("control_rate", 1000.0);   // 原车射击 1ms

        // 目标转速（rad/s，电机侧）—— 照抄实车调好的值
        fric_l_speed_ = declare_parameter("friction_l_speed", -655.0);
        fric_r_speed_ = declare_parameter("friction_r_speed", 655.0);
        trigger_speed_ = declare_parameter("trigger_speed", 690.0);
        trigger_speed_reverse_ = declare_parameter("trigger_speed_reverse", -280.0);
        // 摩擦轮软启动斜坡（原车 ShootReference()：FRIC_READY 时
        //   ref = ±0.675 rad/s 每 ms，1s 后到位 → 0.675/ms = 675 rad/s²）。
        // 直接给 ±655 rad/s 会让速度环瞬间顶到 max_out（0.3 N·m ≈ 14A/轮），
        // 两个摩擦轮同时顶 = ~28A 冲击；裁判系统/电源都不喜欢这种台阶。
        spinup_ramp_rate_ = declare_parameter("spinup_ramp_rate", 675.0);

        // 防堵转
        block_speed_threshold_ = declare_parameter("block_speed_threshold", 5.0);
        block_time_ms_ = declare_parameter("block_time_ms", 170);
        reverse_time_ms_ = declare_parameter("reverse_time_ms", 110);

        // 热量
        heat_per_shot_ = declare_parameter("heat_per_shot", 10);
        heat_reserved_ = declare_parameter("heat_reserved", 75);
        single_shot_gap_ms_ = declare_parameter("single_shot_gap_ms", 250);
        command_timeout_sec_ = declare_parameter("command_timeout_sec", 0.3);
        allow_no_referee_fire_ = declare_parameter("allow_no_referee_fire", false);
        // 上游开火是否必须有 tracking（已锁定）标志。默认 true。
        // 实车那份 C 板 fork 把这道门删掉了（官方是 if (GetSCcmdtracking())），
        // 结果自瞄丢目标后只要 fire 还是 1 就继续泼弹。
        require_tracking_to_fire_ = declare_parameter("require_tracking_to_fire", true);

        Pid::Gains fg;
        fg.kp = declare_parameter("friction_kp", 0.012014);
        fg.ki = declare_parameter("friction_ki", 1.52563e-6);
        fg.kd = declare_parameter("friction_kd", 8.20027e-5);
        fg.max_out = declare_parameter("friction_max_out", 0.305126);
        fg.max_iout = declare_parameter("friction_max_iout", 0.0209774);
        fg.d_cutoff_hz = declare_parameter("friction_d_cutoff_hz", 100.0);
        fric_l_pid_.set_gains(fg);
        fric_r_pid_.set_gains(fg);

        Pid::Gains tg;
        tg.kp = declare_parameter("trigger_kp", 1.6e-3);
        tg.ki = declare_parameter("trigger_ki", 1.5e-6);
        tg.kd = declare_parameter("trigger_kd", 2.5e-6);
        tg.max_out = declare_parameter("trigger_max_out", 0.05);
        tg.max_iout = declare_parameter("trigger_max_iout", 0.005);
        tg.d_cutoff_hz = declare_parameter("trigger_d_cutoff_hz", 100.0);
        trigger_pid_.set_gains(tg);
        trigger_max_out_ = tg.max_out;
        g_["friction"] = fg;
        g_["trigger"] = tg;

        // ---- 参数热更新 ----
        // 回调里 get_parameter() 是旧值，必须用回调带进来的 p
        for (const char* grp : {"friction", "trigger"}) {
            const std::string k{grp};
            bind_gain(k + "_kp", k, &g_[k].kp);
            bind_gain(k + "_ki", k, &g_[k].ki);
            bind_gain(k + "_kd", k, &g_[k].kd);
            bind_gain(k + "_max_out", k, &g_[k].max_out);
            bind_gain(k + "_max_iout", k, &g_[k].max_iout);
        }
        params_.on("friction_l_speed",
                   [this](const rclcpp::Parameter& p) { fric_l_speed_ = p.as_double(); });
        params_.on("friction_r_speed",
                   [this](const rclcpp::Parameter& p) { fric_r_speed_ = p.as_double(); });
        params_.on("trigger_speed",
                   [this](const rclcpp::Parameter& p) { trigger_speed_ = p.as_double(); });
        params_.on("block_time_ms",
                   [this](const rclcpp::Parameter& p) { block_time_ms_ = p.as_int(); });
        params_.on("reverse_time_ms",
                   [this](const rclcpp::Parameter& p) { reverse_time_ms_ = p.as_int(); });
        params_.on("heat_reserved",
                   [this](const rclcpp::Parameter& p) { heat_reserved_ = p.as_int(); });
        params_.on("require_tracking_to_fire", [this](const rclcpp::Parameter& p) {
            require_tracking_to_fire_ = p.as_bool();
        });

        cmd_pub_ = create_publisher<sentry_msgs::msg::MotorCommandArray>(
            "/sentry/shoot/motor_commands", rclcpp::QoS(10));
        state_pub_ = create_publisher<sentry_msgs::msg::ShootState>(
            "/sentry/shoot/state", rclcpp::SensorDataQoS());

        motor_sub_ = create_subscription<sentry_msgs::msg::DjiMotorStateArray>(
            "/sentry/motors", rclcpp::SensorDataQoS(),
            [this](sentry_msgs::msg::DjiMotorStateArray::SharedPtr m) { on_motors(*m); });
        rc_sub_ = create_subscription<sentry_msgs::msg::RemoteControl>(
            "/sentry/remote_control", rclcpp::SensorDataQoS(),
            [this](sentry_msgs::msg::RemoteControl::SharedPtr m) { rc_ = *m; rc_stamp_ = now(); });
        referee_sub_ = create_subscription<sentry_msgs::msg::RefereeStatus>(
            "/sentry/referee/status", rclcpp::QoS(10),
            [this](sentry_msgs::msg::RefereeStatus::SharedPtr m) { referee_ = *m; });
        // ⚠️ 这里必须是 best_effort：
        //    DDS 的匹配规则是"订阅端请求的可靠性不能高于发布端提供的"，
        //    而 /sentry/command 的发布端是**外部**自瞄/决策程序（本仓库里没有）。
        //    如果它用 best_effort（Python 的 qos_profile_sensor_data 很常见），
        //    用 rclcpp::QoS(10)（= RELIABLE）订阅就**一帧都收不到、还不报错** ——
        //    现象是"自瞄给了目标但底盘不动"，极难查。
        //    best_effort 订阅对 RELIABLE / BEST_EFFORT 两种发布端都兼容；
        //    周期命令丢一两帧无所谓，超时由 command_timeout_sec_ 兜底。
        command_sub_ = create_subscription<sentry_msgs::msg::SentryCommand>(
            "/sentry/command", rclcpp::QoS(10).best_effort(),
            [this](sentry_msgs::msg::SentryCommand::SharedPtr m) {
                command_ = *m;
                command_stamp_ = now();
            });

        tuner_.init(this, "shoot");
        params_.install();

        timer_ = create_wall_timer(
            std::chrono::duration<double>(1.0 / control_rate_), [this] { control_loop(); });
        last_time_ = std::chrono::steady_clock::now();

        RCLCPP_INFO(get_logger(), "shoot_controller 就绪：摩擦轮 %.0f / %.0f rad/s",
                    fric_l_speed_, fric_r_speed_);
        RCLCPP_INFO(get_logger(),
                    "支持热更新： ros2 param set /shoot_controller trigger_kp <值>");
    }

private:
    void on_motors(const sentry_msgs::msg::DjiMotorStateArray& msg) {
        for (const auto& m : msg.motors) {
            if (m.can_bus != can_bus_)
                continue;
            // ⚠️ 必须按 (type, id) 匹配。CAN2 上 M3508 id1/2 与 GM6020 id1/2 ID 重复，
            //    只按 id 过滤时，列表排在后面的 gimbal_yaw/pitch 会覆盖摩擦轮反馈
            //    （fric_l_vel_ 变成云台角速度 → 摩擦轮 PID 恒饱和）。
            // ⚠️ isfinite 而不是 isnan：+Inf 也能骗过 isnan
            const bool ok = m.online && std::isfinite(m.velocity);
            if (m.motor_type == sentry_msgs::msg::DjiMotorState::TYPE_M3508 &&
                m.motor_id == static_cast<uint8_t>(fric_l_id_)) {
                fric_l_valid_ = ok;
                if (ok) fric_l_vel_ = m.velocity;
            } else if (m.motor_type == sentry_msgs::msg::DjiMotorState::TYPE_M3508 &&
                       m.motor_id == static_cast<uint8_t>(fric_r_id_)) {
                fric_r_valid_ = ok;
                if (ok) fric_r_vel_ = m.velocity;
            } else if (m.motor_type == sentry_msgs::msg::DjiMotorState::TYPE_M2006 &&
                       m.motor_id == static_cast<uint8_t>(trigger_id_)) {
                trigger_valid_ = ok;
                if (ok) trigger_vel_ = m.velocity;
            }
        }
    }

    bool rc_online() const {
        return rc_.online && (now() - rc_stamp_).seconds() < 0.3;
    }

    // -------------------------------------------------------------------------
    void control_loop() {
        const auto t = std::chrono::steady_clock::now();
        const double dt = std::chrono::duration<double>(t - last_time_).count();
        last_time_ = t;

        // ---- 1. 模式 ----
        uint8_t mode;
        if (!rc_online()) {
            mode = sentry_msgs::msg::ShootState::MODE_SAFE;
        } else if (rc_.s[0] == 2) {                 // 下档
            mode = sentry_msgs::msg::ShootState::MODE_SAFE;
        } else if (rc_.s[0] == 3) {                 // 中档
            mode = sentry_msgs::msg::ShootState::MODE_LOAD_STOP;
        } else {                                    // 上档
            // ⚠️ 上游崩溃后不能继续用最后的 fire 指令，否则会一直开火
            const bool cmd_fresh =
                command_.take_over &&
                (now() - command_stamp_).seconds() < command_timeout_sec_;
            // ⚠️ 上游开火必须**同时**有"已锁定"标志。
            //    实车那份 C 板代码是 if (GetScCmdFire()) 直接打，
            //    tracking 标志位没人消费 —— 自瞄丢目标后只要 fire 还是 1
            //    就继续泼弹（官方新版 SRpp_RMUL2026 那边有
            //    if (GetSCcmdtracking()) 这道门，被这个 fork 删掉了，
            //    见 docs/AIM_SAFETY.md）。
            //    遥控器手拨开火（mouse_left）不受这条限制，方便检录/清弹。
            const bool upstream_fire = cmd_fresh && (command_.fire != 0) &&
                                       (!require_tracking_to_fire_ || command_.tracking);
            if (cmd_fresh && command_.fire != 0 && require_tracking_to_fire_ &&
                !command_.tracking) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                     "上游请求开火但 tracking=false（未锁定）-> 拒绝开火");
            }
            const bool fire_cmd = cmd_fresh ? upstream_fire : (rc_.mouse_left != 0);
            const bool single = cmd_fresh ? (command_.fire == 1) : false;
            if (!fire_cmd)
                mode = sentry_msgs::msg::ShootState::MODE_LOAD_READY;
            else
                mode = single ? sentry_msgs::msg::ShootState::MODE_LOAD_SINGLE
                              : sentry_msgs::msg::ShootState::MODE_LOAD_FIRE;
        }

        // ---- 2. 热量检查 ----
        const bool heat_ok = heat_allows_shot();

        // ---- 3. 摩擦轮 ----
        double fric_l_cur = 0.0, fric_r_cur = 0.0;
        tuner_.check_watchdog();
        if (mode != sentry_msgs::msg::ShootState::MODE_SAFE && fric_l_valid_ && fric_r_valid_) {
            double sp_l = tuner_.value("shoot_friction_l", fric_l_speed_);
            double sp_r = tuner_.value("shoot_friction_r", fric_r_speed_);
            // 软启动：只限制"往大里加"，减小/停车立刻跟随（和原车的
            // FRIC_NOT_READY → ref=0 一致，安全档要能马上停）。
            const double target_mag = std::max(std::abs(sp_l), std::abs(sp_r));
            if (fric_ref_mag_ < target_mag) {
                fric_ref_mag_ =
                    std::min(target_mag, fric_ref_mag_ + spinup_ramp_rate_ * dt);
                const double scale = (target_mag > 1e-9) ? (fric_ref_mag_ / target_mag) : 1.0;
                sp_l *= scale;
                sp_r *= scale;
            } else {
                fric_ref_mag_ = target_mag;
            }
            fric_l_cur = fric_l_pid_.calc(sp_l, fric_l_vel_, dt);
            fric_r_cur = fric_r_pid_.calc(sp_r, fric_r_vel_, dt);
            tuner_.publish("shoot_friction_l", sp_l, fric_l_vel_, fric_l_cur);
            tuner_.publish("shoot_friction_r", sp_r, fric_r_vel_, fric_r_cur);
        } else {
            fric_l_pid_.reset();
            fric_r_pid_.reset();
            fric_ref_mag_ = 0.0;   // 停车后斜坡从头开始（与原车 FRIC_NOT_READY 一致）
        }

        // ---- 4. 拨弹 + 防堵转 ----
        double trigger_cur = 0.0;
        bool want_trigger = false;
        switch (mode) {
        case sentry_msgs::msg::ShootState::MODE_LOAD_FIRE:
            want_trigger = heat_ok;
            break;
        case sentry_msgs::msg::ShootState::MODE_LOAD_SINGLE: {
            const auto since = (t - last_shot_time_);
            if (heat_ok && !single_pending_ &&
                std::chrono::duration_cast<std::chrono::milliseconds>(since).count() >
                    single_shot_gap_ms_) {
                single_pending_ = true;
                single_start_ = t;
            }
            if (single_pending_) {
                want_trigger = true;
                if (std::chrono::duration_cast<std::chrono::milliseconds>(t - single_start_)
                        .count() > 60) {
                    single_pending_ = false;
                    last_shot_time_ = t;
                }
            }
            break;
        }
        default:
            break;
        }

        if (want_trigger && trigger_valid_) {
            // 防堵转状态机
            if (anti_jam_) {
                const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(t - jam_time_)
                                    .count();
                if (ms < reverse_time_ms_) {
                    trigger_cur = trigger_pid_.calc(trigger_speed_reverse_, trigger_vel_, dt);
                    anti_jam_active_ = true;
                } else {
                    anti_jam_ = false;
                    anti_jam_active_ = false;
                    trigger_pid_.reset();
                }
            } else {
                const double sp = tuner_.value("shoot_trigger", trigger_speed_);
                trigger_cur = trigger_pid_.calc(sp, trigger_vel_, dt);
                tuner_.publish("shoot_trigger", sp, trigger_vel_, trigger_cur);
                // 转速上不去且给了足够电流 -> 判定堵转
                if (std::abs(trigger_vel_) < block_speed_threshold_ &&
                    std::abs(trigger_cur) > 0.8 * trigger_max_out_) {
                    if (block_since_ == std::chrono::steady_clock::time_point{})
                        block_since_ = t;
                    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                        t - block_since_).count();
                    if (ms > block_time_ms_) {
                        anti_jam_ = true;
                        jam_time_ = t;
                        block_since_ = {};
                        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                             "拨弹盘堵转，反转脱困");
                    }
                } else {
                    block_since_ = {};
                }
            }
        } else {
            trigger_pid_.reset();
            anti_jam_ = false;
            anti_jam_active_ = false;
        }

        // ---- 5. 下发 ----
        sentry_msgs::msg::MotorCommandArray out;
        out.header.stamp = now();
        // 输出端最大转矩：M3508@1:1 = 0.3125 N·m，M2006@1:1 = 0.05 N·m
        const double nan = std::numeric_limits<double>::quiet_NaN();
        auto add = [&](int64_t id, uint8_t type, double torque, double lim, bool valid) {
            sentry_msgs::msg::MotorCommand c;
            c.can_bus = static_cast<uint8_t>(can_bus_);
            c.motor_type = type;
            c.motor_id = static_cast<uint8_t>(id);
            c.control_torque = valid ? std::clamp(torque, -lim, lim) : nan;
            out.commands.push_back(c);
        };
        const bool fric_on = (mode != sentry_msgs::msg::ShootState::MODE_SAFE);
        constexpr uint8_t kT3508 = sentry_msgs::msg::DjiMotorState::TYPE_M3508;
        constexpr uint8_t kT2006 = sentry_msgs::msg::DjiMotorState::TYPE_M2006;
        add(fric_l_id_, kT3508, fric_l_cur, 0.3125, fric_l_valid_ && fric_on);
        add(fric_r_id_, kT3508, fric_r_cur, 0.3125, fric_r_valid_ && fric_on);
        add(trigger_id_, kT2006, trigger_cur, 0.05, trigger_valid_ && want_trigger);
        cmd_pub_->publish(out);

        // ---- 6. 状态 ----
        sentry_msgs::msg::ShootState st;
        st.header.stamp = now();
        st.friction_velocity[0] = static_cast<float>(fric_l_vel_);
        st.friction_velocity[1] = static_cast<float>(fric_r_vel_);
        st.trigger_velocity = static_cast<float>(trigger_vel_);
        st.ref_friction = static_cast<float>(fric_r_speed_);
        st.ref_trigger = static_cast<float>(trigger_speed_);
        st.heat = referee_.shooter_heat_17mm;
        st.heat_limit = referee_.shooter_heat_limit;
        const int limit = static_cast<int>(referee_.shooter_heat_limit) - heat_reserved_;
        const int remain = std::max(0, limit - static_cast<int>(referee_.shooter_heat_17mm));
        st.heat_remaining = static_cast<uint16_t>(remain / std::max(1, heat_per_shot_));
        st.mode = mode;
        st.anti_jam_active = anti_jam_active_;
        state_pub_->publish(st);
    }

    void bind_gain(const std::string& name, const std::string& grp, double* field) {
        params_.on(name, [this, grp, field](const rclcpp::Parameter& p) {
            *field = p.as_double();
            apply_gains(grp);
        });
    }

    void apply_gains(const std::string& grp) {
        const auto& g = g_.at(grp);
        if (grp == "friction") {
            fric_l_pid_.set_gains(g);
            fric_r_pid_.set_gains(g);
        } else if (grp == "trigger") {
            trigger_pid_.set_gains(g);
            trigger_max_out_ = g.max_out;
        }
        RCLCPP_INFO(get_logger(), "[tuner] %s 增益 kp=%.3f ki=%.4f kd=%.3f (max_out=%.0f)",
                    grp.c_str(), g.kp, g.ki, g.kd, g.max_out);
    }

    bool heat_allows_shot() const {
        // 裁判系统没接时不限制（训练模式），但比赛模式下必须禁火。
        // 参数 allow_no_referee_fire 默认 false：没有裁判数据就不允许开火，
        // 避免裁判串口一断就无限开火（过热扣血 / 判罚）。
        if (!referee_.online)
            return allow_no_referee_fire_;
        const int limit = static_cast<int>(referee_.shooter_heat_limit) - heat_reserved_;
        return static_cast<int>(referee_.shooter_heat_17mm) + heat_per_shot_ <= limit;
    }

    // ---- 参数 ----
    int64_t can_bus_ = 2, fric_l_id_ = 1, fric_r_id_ = 2, trigger_id_ = 3;
    double control_rate_ = 500.0;
    double fric_l_speed_ = -655.0, fric_r_speed_ = 655.0;
    double trigger_speed_ = 690.0, trigger_speed_reverse_ = -280.0;
    double spinup_ramp_rate_ = 675.0;   // rad/s²，摩擦轮软启动斜坡
    double block_speed_threshold_ = 5.0;
    int block_time_ms_ = 170, reverse_time_ms_ = 110;
    int heat_per_shot_ = 10, heat_reserved_ = 75, single_shot_gap_ms_ = 250;
    double command_timeout_sec_ = 0.3;
    bool allow_no_referee_fire_ = false;
    bool require_tracking_to_fire_ = true;
    rclcpp::Time command_stamp_{0, 0, RCL_ROS_TIME};
    double trigger_max_out_ = 0.05;

    // ---- 状态 ----
    double fric_l_vel_ = 0.0, fric_r_vel_ = 0.0, trigger_vel_ = 0.0;
    bool fric_l_valid_ = false, fric_r_valid_ = false, trigger_valid_ = false;

    double fric_ref_mag_ = 0.0;   // 软启动用的当前摩擦轮目标幅值

    bool anti_jam_ = false, anti_jam_active_ = false;
    std::chrono::steady_clock::time_point block_since_{};
    std::chrono::steady_clock::time_point jam_time_{};

    bool single_pending_ = false;
    std::chrono::steady_clock::time_point single_start_{};
    std::chrono::steady_clock::time_point last_shot_time_{};

    Pid fric_l_pid_, fric_r_pid_, trigger_pid_;
    std::map<std::string, Pid::Gains> g_;
    ParamBridge params_{this};
    LoopTester tuner_;

    sentry_msgs::msg::RemoteControl rc_{};
    rclcpp::Time rc_stamp_{0, 0, RCL_ROS_TIME};
    sentry_msgs::msg::RefereeStatus referee_{};
    sentry_msgs::msg::SentryCommand command_{};

    std::chrono::steady_clock::time_point last_time_;

    rclcpp::Publisher<sentry_msgs::msg::MotorCommandArray>::SharedPtr cmd_pub_;
    rclcpp::Publisher<sentry_msgs::msg::ShootState>::SharedPtr state_pub_;
    rclcpp::Subscription<sentry_msgs::msg::DjiMotorStateArray>::SharedPtr motor_sub_;
    rclcpp::Subscription<sentry_msgs::msg::RemoteControl>::SharedPtr rc_sub_;
    rclcpp::Subscription<sentry_msgs::msg::RefereeStatus>::SharedPtr referee_sub_;
    rclcpp::Subscription<sentry_msgs::msg::SentryCommand>::SharedPtr command_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace sentry_control

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<sentry_control::ShootControllerNode>());
    rclcpp::shutdown();
    return 0;
}