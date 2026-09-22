// 哨兵 RMCS 自瞄 <-> sentry-rmcs ROS2 桥（RMCS 组件）
//   RMCS -> ROS2 : /auto_aim/{should_control,should_shoot,control_direction}
//                  -> /sentry/autoaim_out (Float64MultiArray = [dx,dy,dz,control,shoot])
//   ROS2 -> RMCS : /sentry/imu_raw (Float64MultiArray = [qx,qy,qz,qw,gx,gy,gz])
//                  -> /gimbal/auto_aim/imu_snapshot (rmcs_msgs::ImuSnapshot)
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/imu_snapshot.hpp>
#include <rmcs_msgs/robot_id.hpp>
#include <Eigen/Geometry>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>

namespace rmcs {

class SentryAdapterComponent final : public rmcs_executor::Component {
public:
    SentryAdapterComponent() {
        static const double kNaN = std::numeric_limits<double>::quiet_NaN();
        register_input("/auto_aim/should_control", should_control_, false);
        register_input("/auto_aim/should_shoot", should_shoot_, false);
        register_input("/auto_aim/control_direction", direction_, false);   // 输入第 3 参是 required，不是默认值
        // ⚠️ 采集组件把这个话题注册为 Event 输入 -> 这里必须是 Event 输出（不能用普通 Output）
        register_output("/gimbal/auto_aim/imu_snapshot", imu_snapshot_);
        // 相机 Line2 -> C 板 GPIO capture 的曝光时间戳，原样是 0.25us/LSB。
        register_output("/gimbal/auto_aim/exposure_signal", exposure_signal_);
        // 裁判系统机器人 ID -> 自瞄的 /referee/id（它据此判敌我颜色）。
        // ⚠️ 只在"在线且 ID 合法"时写入：一旦写过，RMCS 侧 robot_id.ready() 就为真，
        //    会**绕过** dangerous_fallback。所以绝不能在没数据时先写 UNKNOWN。
        // 2026-09-22：不接这个之前只能开 dangerous_fallback（RMCS 注明"严禁比赛时启用"），
        // 会把身份强绑红方 -> 实测出现偏 150°+ 的假目标方向。
        register_output("/referee/id", robot_id_);
        // 上游前馈：/auto_aim/ff_v 是"视线角速度向量"(世界系, rad/s, 见 rune.cpp:102
        // ff_v = world.cross(world_v)/distance^2)。引出给桥转成云台坐标系的
        // yaw/pitch 角速度前馈 —— 这是"锁得死"的关键（仿真 s1：kp 单改不够，
        // 前馈才能把 2rad/s 目标下的跟随误差从 0.092 降到 ~0.045 rad）。
        register_input("/auto_aim/ff_v", ff_v_, false);

        pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/sentry/autoaim_out", rclcpp::QoS(10).best_effort());
        pub_ff_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/sentry/autoaim_ff_v", rclcpp::QoS(10).best_effort());
        sub_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/sentry/imu_raw", rclcpp::QoS(10).best_effort(),
            [this](std_msgs::msg::Float64MultiArray::SharedPtr msg) { on_imu(*msg); });
        sub_id_ = node_->create_subscription<std_msgs::msg::Int32>(
            "/sentry/referee_id", rclcpp::QoS(10).reliable(),
            [this](std_msgs::msg::Int32::SharedPtr msg) { on_referee_id(*msg); });
        // sentry_bridge 用 SensorDataQoS(best effort) 发；这里必须 best-effort 才能收到。
        sub_exposure_ = node_->create_subscription<std_msgs::msg::UInt32>(
            "/sentry/camera_exposure_quarter_us", rclcpp::QoS(10).best_effort(),
            [this](std_msgs::msg::UInt32::SharedPtr msg) { on_exposure(*msg); });
        RCLCPP_INFO(
            node_->get_logger(),
            "sentry_adapter ready: RMCS auto_aim -> /sentry/autoaim_out ; /sentry/imu_raw -> ImuSnapshot");
    }

    void update() override {
        if (rclcpp::ok())
            rclcpp::spin_some(node_);
        // 裁判 ID 只在收到有效值时写一次（写多了会反复触发 RMCS 侧的回调）
        if (pending_id_valid_ && !id_published_) {
            *robot_id_ = rmcs_msgs::RobotId{static_cast<uint8_t>(pending_id_)};
            id_published_ = true;
            RCLCPP_INFO(node_->get_logger(), "referee id -> RMCS /referee/id = %d", pending_id_);
        }
        if (!direction_.ready())
            return;
        if (ff_v_.ready()) {
            const auto ff = *ff_v_;
            std_msgs::msg::Float64MultiArray ffo;
            ffo.data = {ff.x(), ff.y(), ff.z()};
            pub_ff_->publish(ffo);
        }
        const auto d = *direction_;
        std_msgs::msg::Float64MultiArray out;
        out.data = {d.x(), d.y(), d.z(),
                    should_control_.ready() && *should_control_ ? 1.0 : 0.0,
                    should_shoot_.ready() && *should_shoot_ ? 1.0 : 0.0};
        pub_->publish(out);
    }

private:
    void on_referee_id(const std_msgs::msg::Int32& msg) {
        if (msg.data <= 0 || msg.data > 255)
            return;
        if (msg.data != pending_id_) {
            pending_id_ = msg.data;
            id_published_ = false;      // ID 变了要重新下发（换阵营/换机器人）
        }
        pending_id_valid_ = true;
    }

    void on_exposure(const std_msgs::msg::UInt32& msg) {
        if (msg.data == 0)
            return;
        exposure_signal_.emit(rmcs_msgs::BoardClock::time_point{
            rmcs_msgs::BoardClock::duration{static_cast<std::int64_t>(msg.data)}});
    }

    void on_imu(const std_msgs::msg::Float64MultiArray& msg) {
        if (msg.data.size() < 7)
            return;
        rmcs_msgs::ImuSnapshot snap;
        snap.orientation = Eigen::Quaterniond(msg.data[3], msg.data[0], msg.data[1], msg.data[2]);
        snap.orientation.normalize();
        snap.gyro_body = Eigen::Vector3d(msg.data[4], msg.data[5], msg.data[6]);
        // 节流日志：现场确认"我们的 IMU 真的喂给自瞄了"
        RCLCPP_INFO_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 5000,
            "imu -> RMCS: q=(%.3f,%.3f,%.3f,%.3f) gyro=(%.3f,%.3f,%.3f)", snap.orientation.w(),
            snap.orientation.x(), snap.orientation.y(), snap.orientation.z(), snap.gyro_body.x(),
            snap.gyro_body.y(), snap.gyro_body.z());
        // 硬件同步用：第八项是 C 板 gyro_timestamp_quarter_us。
        // 老上游只发 7 项时退化为 steady_clock，保证不把桥直接打死。
        const bool has_board_stamp =
            msg.data.size() >= 8 && std::isfinite(msg.data[7]) && msg.data[7] > 0.0;
        if (has_board_stamp) {
            snap.timestamp = rmcs_msgs::BoardClock::time_point{
                rmcs_msgs::BoardClock::duration{
                    static_cast<std::int64_t>(msg.data[7])}};
        } else {
            snap.timestamp = rmcs_msgs::BoardClock::time_point{
                std::chrono::duration_cast<rmcs_msgs::BoardClock::duration>(
                    std::chrono::steady_clock::now().time_since_epoch())};
        }
        imu_snapshot_.emit(snap);
    }

    std::shared_ptr<rclcpp::Node> node_ = std::make_shared<rclcpp::Node>("sentry_adapter");
    InputInterface<bool> should_control_;
    InputInterface<bool> should_shoot_;
    InputInterface<Eigen::Vector3d> direction_;
    InputInterface<Eigen::Vector3d> ff_v_;
    EventOutputInterface<rmcs_msgs::ImuSnapshot> imu_snapshot_;
    EventOutputInterface<rmcs_msgs::BoardClock::time_point> exposure_signal_;
    OutputInterface<rmcs_msgs::RobotId> robot_id_;
    int pending_id_ = 0;
    bool pending_id_valid_ = false;
    bool id_published_ = false;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_ff_;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_id_;
    rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr sub_exposure_;
};

}  // namespace rmcs

PLUGINLIB_EXPORT_CLASS(rmcs::SentryAdapterComponent, rmcs_executor::Component)
