// =============================================================================
//  referee —— 裁判系统解析
//
//  迁移自 StandardRobotpp/application/referee/referee.c
//
//  数据通路：
//    C 板 USART1 ──librmcs──> /sentry/referee/rx (原始字节)
//                              ↓ 本节点解帧
//                            /sentry/referee/status (结构化)
//
//  C 板不再解析裁判系统，只做串口透传。
// =============================================================================
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>

#include <sentry_msgs/msg/referee_status.hpp>

#include "sentry_referee/protocol.hpp"

namespace sentry_referee {


namespace {
template <typename T>
T read_le(const uint8_t* p) {
    T v{};
    std::memcpy(&v, p, sizeof(T));
    return v;
}
}  // namespace

// =============================================================================
class RefereeNode : public rclcpp::Node {
public:
    RefereeNode() : Node("referee") {
        timeout_sec_ = declare_parameter("timeout_sec", 1.0);

        status_pub_ = create_publisher<sentry_msgs::msg::RefereeStatus>(
            "/sentry/referee/status", rclcpp::QoS(10));

        // ⚠️ QoS 必须与发布端**兼容**，否则 DDS 根本不建立匹配 —— 收不到任何一帧，
        //    而且不会报错（只有 `ros2 topic info -v` 能看到 "0 matched"）。
        //
        // bridge 的 /sentry/referee/rx 是 `QoS(100).best_effort()`（librmcs 的 I/O
        // 线程上不能阻塞，见 board_bridge_node.cpp 的说明）。
        // DDS 规则：订阅端请求的可靠性**不能高于**发布端提供的。
        // 这里原来写 `rclcpp::QoS(200)`（默认 RELIABLE，> BEST_EFFORT）→
        // 永远匹配不上 → 裁判数据一直是 0 → shoot 的 allow_no_referee_fire=false
        // 让拨弹**永远打不出去**（摩擦轮还能转，现象很迷惑）。
        rx_sub_ = create_subscription<std_msgs::msg::UInt8MultiArray>(
            "/sentry/referee/rx", rclcpp::QoS(200).best_effort(),
            [this](std_msgs::msg::UInt8MultiArray::SharedPtr m) { on_bytes(*m); });

        // 定时把状态发出去（裁判数据是 10Hz 左右，这里也按 10Hz 汇总发布）
        timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { publish(); });

        // ⚠️ 初值必须是"很久以前"，不能是 now()：
        //    否则节点启动后的 timeout_sec_（1s）内 online 会被算成 true ——
        //    "还没收到任何裁判数据"≠"裁判系统在线"。
        //    （当前下游是 fail-closed 的，不会因此开火，但语义必须正确。）
        last_rx_ = std::chrono::steady_clock::time_point{};
        RCLCPP_INFO(get_logger(), "referee 就绪，等待 /sentry/referee/rx");
    }

private:
    void on_bytes(const std_msgs::msg::UInt8MultiArray& m) {
        if (m.data.empty())
            return;
        // 收到任何字节（哪怕还没解出完整帧）就刷新"最近有数据"时间戳。
        // ⚠️ 这里必须是 now()；上面构造函数才用 time_point{} 表示"从来没有"。
        last_rx_ = std::chrono::steady_clock::now();
        parser_.push(m.data.data(), m.data.size(),
                     [this](const FrameParser::Frame& f) { on_frame(f); });
    }

    void on_frame(const FrameParser::Frame& f) {
        const auto* d = f.data.data();
        const size_t n = f.data.size();

        switch (f.cmd_id) {
        case CmdId::kGameStatus:
            // referee.h:51-52 —— 0x0001 的 byte0 是
            //   game_type:4 (低 4 位) | game_progress:4 (高 4 位)
            if (n >= 3) {
                st_.game_progress = static_cast<uint8_t>(d[0] >> 4);
                st_.stage_remain_time = read_le<uint16_t>(d + 1);
            }
            break;

        case CmdId::kRobotStatus:
            // referee.h robot_status_t（0x0201）的精确布局：
            //   +0  robot_id                (u8)
            //   +1  robot_level             (u8)
            //   +2  current_HP              (u16)
            //   +4  maximum_HP              (u16)
            //   +6  shooter_barrel_cooling_value (u16)
            //   +8  shooter_barrel_heat_limit    (u16)  ← 热量上限只在这里
            //   +10 chassis_power_limit          (u16)
            if (n >= 12) {
                st_.robot_id = d[0];
                st_.robot_level = d[1];
                st_.hp = read_le<uint16_t>(d + 2);
                st_.max_hp = read_le<uint16_t>(d + 4);
                st_.heat_limit = read_le<uint16_t>(d + 8);
                st_.chassis_power_limit = static_cast<float>(read_le<uint16_t>(d + 10));
            }
            // 阵营：RM 里己方 ID 1..9 为红，101..109 为蓝
            st_.team_color = (st_.robot_id >= 100) ? 1 : 0;
            break;

        case CmdId::kPowerHeat:
            // referee.h power_heat_data_t（0x0202）的精确布局：
            //   +0  reserved1 (u16)
            //   +2  reserved2 (u16)
            //   +4  reserved  (float)
            //   +8  buffer_energy            (u16)
            //   +10 shooter_17mm_barrel_heat (u16)  ← 当前热量
            //   +12 shooter_42mm_barrel_heat (u16)  ← ⚠️ 不是热量上限！
            //
            // 0x0202 报里根本没有 heat_limit 字段，热量上限只在 0x0201。
            // 之前在这里把 d+12 当成 heat_limit，会被 42mm 热量（哨兵恒为 0）
            // 覆盖成 0，导致 shoot_controller 判定永远不能开火。
            if (n >= 12) {
                st_.chassis_power = read_le<float>(d + 4);
                st_.buffer_energy = static_cast<float>(read_le<uint16_t>(d + 8));
                st_.heat = read_le<uint16_t>(d + 10);
            }
            break;

        case CmdId::kProjectileAllowance:
            // referee.h projectile_allowance_t（0x0208）：
            //   +0 projectile_allowance_17mm (u16)
            //   +2 projectile_allowance_42mm (u16)
            //   +4 remaining_gold_coin       (u16)
            if (n >= 2)
                st_.projectile_allowance = read_le<uint16_t>(d + 0);
            break;

        default:
            break;
        }
    }

    void publish() {
        const auto now_t = std::chrono::steady_clock::now();
        const double age = std::chrono::duration<double>(now_t - last_rx_).count();
        st_.online = age < timeout_sec_;

        sentry_msgs::msg::RefereeStatus msg;
        msg.header.stamp = now();
        msg.online = st_.online;
        msg.robot_id = st_.robot_id;
        msg.robot_level = st_.robot_level;
        msg.hp = st_.hp;
        msg.max_hp = st_.max_hp;
        msg.shooter_heat_17mm = st_.heat;
        msg.shooter_heat_limit = st_.heat_limit;
        msg.projectile_allowance_17mm = st_.projectile_allowance;
        msg.game_progress = st_.game_progress;
        msg.stage_remain_time = st_.stage_remain_time;
        msg.chassis_power_limit = st_.chassis_power_limit;
        msg.buffer_energy = st_.buffer_energy;
        msg.team_color = st_.team_color;
        status_pub_->publish(msg);
    }

    double timeout_sec_ = 1.0;
    FrameParser parser_;
    Status st_{};
    std::chrono::steady_clock::time_point last_rx_;

    rclcpp::Publisher<sentry_msgs::msg::RefereeStatus>::SharedPtr status_pub_;
    rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr rx_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace sentry_referee

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<sentry_referee::RefereeNode>());
    rclcpp::shutdown();
    return 0;
}