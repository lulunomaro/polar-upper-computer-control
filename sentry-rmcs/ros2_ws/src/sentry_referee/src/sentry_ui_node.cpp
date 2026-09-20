// =============================================================================
//  sentry_ui —— 选手端 UI 绘制
//
//  迁移自 StandardRobotpp/Src/RM_Cilent_UI.c + Src/user_task.c
//
//  原来 C 板自己往裁判系统串口写 UI 包；现在 C 板只做串口透传，
//  所以 UI 必须在上位机画，再通过 /sentry/referee/tx 发下去。
//
//  画的内容（和原 user_task.c 一致）：
//    - 中心垂线            "091"
//    - 2m / 3m / 5m 距离刻度 "092" "094" "095"
//    - 0m 底边             "096"
//    - 射击指示圈           "097"
//    - 小陀螺指示圈         "098"
//    - 自瞄指示圈           "099"
//    - 文字 shoot / spin / auto_aim
//
//  裁判系统 UI 协议（CMD_ID = 0x0301）：
//    header(5) + CMD_ID(2) + data_cmd_id(2) + sender_id(2) + receiver_id(2)
//             + 图形数据 + CRC16(2)
// =============================================================================
#include <array>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>

#include <sentry_msgs/msg/gimbal_state.hpp>
#include <sentry_msgs/msg/referee_status.hpp>
#include <sentry_msgs/msg/shoot_state.hpp>

#include "sentry_referee/protocol.hpp"

namespace sentry_referee {

namespace {

// ---- 常量（照抄 RM_Cilent_UI.h）----
constexpr uint16_t kCmdRobotInteraction = 0x0301;

constexpr uint16_t kDataIdDelete   = 0x0100;
constexpr uint16_t kDataIdDraw1    = 0x0101;
constexpr uint16_t kDataIdDraw2    = 0x0102;
constexpr uint16_t kDataIdDraw5    = 0x0103;
constexpr uint16_t kDataIdDraw7    = 0x0104;
constexpr uint16_t kDataIdDrawChar = 0x0110;

constexpr uint8_t kOpAdd    = 1;
constexpr uint8_t kOpChange = 2;
constexpr uint8_t kOpDelete = 3;

constexpr uint8_t kTypeLine = 0, kTypeRect = 1, kTypeCircle = 2;
constexpr uint8_t kTypeChar = 7;

constexpr uint8_t kColorMain = 0, kColorYellow = 1, kColorGreen = 2;
constexpr uint8_t kColorOrange = 3, kColorPurple = 4;

// 红方哨兵 = 7，蓝方哨兵 = 107
constexpr uint16_t kRobotIdRedSentry = 7;
constexpr uint16_t kRobotIdBlueSentry = 107;

// -----------------------------------------------------------------------------
// 图形数据结构（15 字节，紧密布局）
//   name[3] + 位域(96 bit)
// -----------------------------------------------------------------------------
#pragma pack(push, 1)
struct GraphData {
    uint8_t name[3];
    uint32_t operate : 3;
    uint32_t type : 3;
    uint32_t layer : 4;
    uint32_t color : 4;
    uint32_t start_angle : 9;
    uint32_t end_angle : 9;
    uint32_t width : 10;
    uint32_t start_x : 11;
    uint32_t start_y : 11;
    uint32_t radius : 10;
    uint32_t end_x : 11;
    uint32_t end_y : 11;
};
static_assert(sizeof(GraphData) == 15, "GraphData 必须是 15 字节");

struct CharData {
    GraphData graph;      // 图形部分复用，type 用 kTypeChar
    uint8_t text[30];
};
#pragma pack(pop)

inline void set_name(uint8_t (&dst)[3], const char* s) {
    dst[0] = static_cast<uint8_t>(s[0]);
    dst[1] = static_cast<uint8_t>(s[1]);
    dst[2] = static_cast<uint8_t>(s[2]);
}

}  // namespace

// =============================================================================
class SentryUiNode : public rclcpp::Node {
public:
    SentryUiNode() : Node("sentry_ui") {
        const auto robot_id = declare_parameter("robot_id", static_cast<int64_t>(kRobotIdRedSentry));
        robot_id_ = static_cast<uint16_t>(robot_id);
        sender_id_ = declare_parameter("sender_id", static_cast<int64_t>(0x0101));

        // 距离刻度等 UI 参数（改车/改分辨率时在这里调）
        const int cx = declare_parameter("center_x", 980);
        const int cy = declare_parameter("center_y", 500);
        cross_half_ = declare_parameter("cross_half_len", 80);
        tick_len_ = declare_parameter("tick_len", 70);
        draw_static_ = declare_parameter("draw_static", true);

        tx_pub_ = create_publisher<std_msgs::msg::UInt8MultiArray>(
            "/sentry/referee/tx", rclcpp::QoS(100));

        shoot_sub_ = create_subscription<sentry_msgs::msg::ShootState>(
            "/sentry/shoot/state", rclcpp::SensorDataQoS(),
            [this](sentry_msgs::msg::ShootState::SharedPtr m) { shoot_ = *m; });
        gimbal_sub_ = create_subscription<sentry_msgs::msg::GimbalState>(
            "/sentry/gimbal/state", rclcpp::SensorDataQoS(),
            [this](sentry_msgs::msg::GimbalState::SharedPtr m) { gimbal_ = *m; });
        referee_sub_ = create_subscription<sentry_msgs::msg::RefereeStatus>(
            "/sentry/referee/status", rclcpp::QoS(10),
            [this](sentry_msgs::msg::RefereeStatus::SharedPtr m) { referee_ = *m; });

        center_x_ = cx;
        center_y_ = cy;

        timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { tick(); });

        RCLCPP_INFO(get_logger(), "sentry_ui 就绪（robot_id=%u, 收到裁判数据后才开始绘制）",
                    static_cast<unsigned>(robot_id_));
    }

private:
    // -------------------------------------------------------------------------
    //  发送一帧 UI 数据
    // -------------------------------------------------------------------------
    void send_ui(uint16_t data_id, const void* payload, size_t payload_len) {
        const size_t total = kHeaderLen + 2 /*CMD_ID*/ + 2 /*data_id*/
                           + 2 /*sender*/ + 2 /*receiver*/ + payload_len + 2 /*CRC16*/;
        std::vector<uint8_t> f(total, 0);

        const uint16_t data_len = static_cast<uint16_t>(total - kHeaderLen);

        f[0] = kSof;
        f[1] = static_cast<uint8_t>(data_len & 0xFF);
        f[2] = static_cast<uint8_t>((data_len >> 8) & 0xFF);
        f[3] = seq_++;
        f[4] = crc8(f.data(), 4);

        auto put16 = [&](size_t off, uint16_t v) {
            f[off] = static_cast<uint8_t>(v & 0xFF);
            f[off + 1] = static_cast<uint8_t>((v >> 8) & 0xFF);
        };
        put16(5, kCmdRobotInteraction);
        put16(7, data_id);
        // ⚠️ 字段顺序：data_cmd_id / Sender_ID / Receiver_ID
        // 原实现（RM_Cilent_UI.c:66-67）是：
        //     Sender_ID   = Robot_ID      （机器人 ID）
        //     Receiver_ID = Cilent_ID     （操作手 ID）
        // 之前写反了，裁判系统会丢弃或投递给错误的客户端。
        put16(9, robot_id_);    // Sender_ID   = 机器人 ID
        put16(11, sender_id_);  // Receiver_ID = 操作手客户端 ID

        if (payload_len > 0)
            std::memcpy(f.data() + 13, payload, payload_len);

        const uint16_t c = crc16(f.data(), total - 2);
        put16(total - 2, c);

        std_msgs::msg::UInt8MultiArray msg;
        msg.data = std::move(f);
        tx_pub_->publish(msg);
    }

    // -------------------------------------------------------------------------
    //  图形构造
    // -------------------------------------------------------------------------
    static GraphData make_line(const char* name, uint8_t layer, uint8_t color, uint16_t width,
                               int x0, int y0, int x1, int y1) {
        GraphData g{};
        set_name(g.name, name);
        g.operate = kOpAdd;
        g.type = kTypeLine;
        g.layer = layer;
        g.color = color;
        g.width = static_cast<uint32_t>(width);
        g.start_x = static_cast<uint32_t>(x0);
        g.start_y = static_cast<uint32_t>(y0);
        g.end_x = static_cast<uint32_t>(x1);
        g.end_y = static_cast<uint32_t>(y1);
        return g;
    }

    static GraphData make_circle(const char* name, uint8_t layer, uint8_t color, uint16_t width,
                                 int cx, int cy, int r) {
        GraphData g{};
        set_name(g.name, name);
        g.operate = kOpAdd;
        g.type = kTypeCircle;
        g.layer = layer;
        g.color = color;
        g.width = static_cast<uint32_t>(width);
        g.start_x = static_cast<uint32_t>(cx);
        g.start_y = static_cast<uint32_t>(cy);
        g.radius = static_cast<uint32_t>(r);
        return g;
    }

    // 一次发两个图形（用 0x0102 数据段）
    void draw2(const GraphData& a, const GraphData& b) {
        uint8_t buf[sizeof(GraphData) * 2];
        std::memcpy(buf, &a, sizeof(a));
        std::memcpy(buf + sizeof(a), &b, sizeof(b));
        send_ui(kDataIdDraw2, buf, sizeof(buf));
    }

    void draw1(const GraphData& a) { send_ui(kDataIdDraw1, &a, sizeof(a)); }

    // -------------------------------------------------------------------------
    //  静态 UI：只画一次
    // -------------------------------------------------------------------------
    void draw_static() {
        const int y = center_y_;

        // 中心垂线 "091"
        draw1(make_line("091", 9, kColorPurple, 3, center_x_, y - 100, center_x_, y + 60));

        // 2m / 3m / 5m / 0m 刻度
        draw2(make_line("092", 9, kColorPurple, 3, center_x_ - 70, y - 52, center_x_ + 70, y - 52),
              make_line("094", 9, kColorPurple, 3, center_x_ - 45, y - 64, center_x_ + 45, y - 64));
        draw2(make_line("095", 9, kColorPurple, 3, center_x_ - 30, y - 71, center_x_ + 25, y - 71),
              make_line("096", 9, kColorPurple, 3, center_x_ - 70, y + 40, center_x_ + 70, y + 40));

        // 指示圈
        draw2(make_circle("097", 9, kColorYellow, 15, center_x_ - 750, y + 300, 15),
              make_circle("098", 8, kColorYellow, 15, center_x_ - 750, y + 200, 15));
        draw1(make_circle("099", 8, kColorYellow, 15, center_x_ - 680, y + 100, 15));

        static_drawn_ = true;
    }

    // -------------------------------------------------------------------------
    //  动态 UI：状态变化时改颜色
    // -------------------------------------------------------------------------
    void update_indicators() {
        const bool shoot_on = shoot_.mode != sentry_msgs::msg::ShootState::MODE_SAFE;
        const bool spin_on = false;   // 小陀螺状态由底盘上报，需要的话接 /sentry/chassis/state
        const bool aim_on = gimbal_.aim_mode == sentry_msgs::msg::GimbalState::AIM_TRACKING;

        auto refresh = [&](const char* name, bool on, bool& last, int cx, int cy) {
            if (on == last)
                return;
            last = on;
            GraphData g = make_circle(name, 9, on ? kColorGreen : kColorYellow, 15, cx, cy, 15);
            g.operate = kOpChange;
            draw1(g);
        };

        const int y = center_y_;
        refresh("097", shoot_on, last_shoot_, center_x_ - 750, y + 300);
        refresh("098", spin_on, last_spin_, center_x_ - 750, y + 200);
        refresh("099", aim_on, last_aim_, center_x_ - 680, y + 100);
    }

    void tick() {
        // 裁判系统没接就不发 UI（避免往串口灌垃圾）
        if (!referee_.online)
            return;
        if (!static_drawn_)
            draw_static();
        if (draw_static_)
            update_indicators();
    }

    // ---- 参数 ----
    uint16_t robot_id_ = kRobotIdRedSentry;
    uint16_t sender_id_ = 0x0101;
    uint8_t seq_ = 0;
    int center_x_ = 980, center_y_ = 500;
    int cross_half_ = 80, tick_len_ = 70;
    bool draw_static_ = true;

    // ---- 状态 ----
    bool static_drawn_ = false;
    bool last_shoot_ = false, last_spin_ = false, last_aim_ = false;

    sentry_msgs::msg::ShootState shoot_{};
    sentry_msgs::msg::GimbalState gimbal_{};
    sentry_msgs::msg::RefereeStatus referee_{};

    rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr tx_pub_;
    rclcpp::Subscription<sentry_msgs::msg::ShootState>::SharedPtr shoot_sub_;
    rclcpp::Subscription<sentry_msgs::msg::GimbalState>::SharedPtr gimbal_sub_;
    rclcpp::Subscription<sentry_msgs::msg::RefereeStatus>::SharedPtr referee_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace sentry_referee

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<sentry_referee::SentryUiNode>());
    rclcpp::shutdown();
    return 0;
}