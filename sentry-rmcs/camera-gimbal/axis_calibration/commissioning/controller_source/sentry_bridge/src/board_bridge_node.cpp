// =============================================================================
//  sentry_bridge —— RMCS 化哨兵的上位机硬件桥
//
//  职责（只做搬运，不做控制）：
//    上行：C 板 USB -> librmcs -> 解析 CAN/IMU/DBUS -> 发 ROS2 话题
//    下行：订阅 ROS2 电机指令 -> 打包 CAN 帧 -> librmcs -> C 板 USB
//
//  控制算法（底盘/云台/射击/功率/热量/姿态解算）全部不在这里，
//  它们是独立的 ROS2 节点，通过 /sentry/* 话题与本节点解耦。
//
//  依赖：librmcs (GPL-3.0)  https://github.com/Alliance-Algorithm/librmcs
// =============================================================================
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <mutex>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include <librmcs/board/c_board.hpp>
#include <rclcpp/rclcpp.hpp>

#include <sentry_bridge/can_ids.hpp>
#include <sentry_bridge/dji_motor.hpp>
#include <sentry_msgs/msg/board_status.hpp>
#include <sentry_msgs/msg/dji_motor_state.hpp>
#include <sentry_msgs/msg/dji_motor_state_array.hpp>
#include <sentry_msgs/msg/imu_sample.hpp>
#include <sentry_msgs/msg/motor_command_array.hpp>
#include <sentry_msgs/msg/remote_control.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <std_msgs/msg/u_int32.hpp>

namespace sentry_bridge {

// -----------------------------------------------------------------------------
// 一台哨兵上所有电机的布局。
// 和 StandardRobotpp/robot_param_sentineil.h 一一对应，改车时只改这里。
//
//   CAN1: chassis 1..4   M3508  ratio 14   reversed: id3, id4
//   CAN2: friction_l 1   M3508  ratio 1
//         friction_r 2   M3508  ratio 1    reversed
//         trigger    3   M2006  ratio 1
//         gimbal_yaw 1   GM6020 ratio 1
//         gimbal_pitch 2 GM6020 ratio 1
// -----------------------------------------------------------------------------
struct MotorSlot {
    const char* name;
    uint8_t can_bus;
    DjiMotor::Config config;
};

inline std::vector<MotorSlot> make_default_layout() {
    constexpr auto kM3508 = MotorType::kM3508;
    constexpr auto kM2006 = MotorType::kM2006;
    constexpr auto kM6020 = MotorType::kGM6020;

    auto cfg = [](MotorType t, uint8_t id, double ratio, bool rev, bool multi) {
        DjiMotor::Config c;
        c.type = t;
        c.id = id;
        c.reduction_ratio = ratio;
        c.reversed = rev;
        c.encoder_zero_point = 0;
        c.multi_turn = multi;
        return c;
    };

    // ⚠️ 关于 reversed：
    //   chassis_omni.c:392-395 的逆运动学**没有**乘 direction，
    //   而 GetDjiFdbData() 也不对反馈乘 direction。
    //   原 param 文件里的 WHEEL_3/4_DIRECTION(-1) 在 omni 路径上是**死宏**
    //   （只有 chassis_mecanum.c:316-319 才用 direction）。
    //   所以底盘 4 个轮子这里全部 reversed=false，和实车行为一致。
    return {
        {"chassis_lf", 1, cfg(kM3508, 1, 14.0, false, true)},
        {"chassis_lb", 1, cfg(kM3508, 2, 14.0, false, true)},
        {"chassis_rb", 1, cfg(kM3508, 3, 14.0, false, true)},
        {"chassis_rf", 1, cfg(kM3508, 4, 14.0, false, true)},
        // ⚠️ 三个射击电机的 reversed 必须都是 false。
        //    C 里（shoot_fric_trigger.c:51,52,60）三者的 MotorInit direction 参数
        //    全是 1，且 set.curr = PID_calc(...) 也不乘 direction。
        //    两个摩擦轮的**反向是靠相反的转速设定值**实现的
        //    （FRIC_R_SPEED=+655 / FRIC_L_SPEED=-655），不是靠电机反向。
        //    如果这里给 R 设 reversed，两个摩擦轮会朝同一 raw 方向转、互相打架。
        {"friction_l", 2, cfg(kM3508, 1, 1.0, false, false)},
        {"friction_r", 2, cfg(kM3508, 2, 1.0, false, false)},
        {"trigger", 2, cfg(kM2006, 3, 1.0, false, false)},
        // 云台用**单圈**编码器角，和 C 的 `ecd*2π/8192 - π` 同口径
        // （C 的角度环是 IMU 增量 + 编码器相对中值融合，见 gimbal_yaw_pitch_direct.c:106-110）
        {"gimbal_yaw", 2, cfg(kM6020, 1, 1.0, false, false)},
        {"gimbal_pitch", 2, cfg(kM6020, 2, 1.0, false, false)},
    };
}

// -----------------------------------------------------------------------------
// DBUS (DT7 / ET08A) 18 字节原始帧解析
// -----------------------------------------------------------------------------
// =============================================================================
//  遥控器解析
//
//  ⚠️ 两种协议，位打包方式一致，但**起始偏移不同**：
//
//    DBUS（DT7，RC_FRAME_LENGTH = 18 字节）
//      byte 0..17 直接就是数据 —— **没有**起始字节。
//      原 remote_control.c 的 sbus_to_rc(sbus_rx_buf[0]) 拿到的就是缓冲区起点。
//
//    SBUS（ET08A / AT9S PRO，SBUS_RC_FRAME_LENGTH = 25 字节）
//      byte 0  = 0x0F 起始字节 → **数据从 byte 1 开始**
//      byte 23 = 标志位（ET08A 正常连接时恒为 0）
//      byte 24 = 0x00 结束
//      原 remote_control.c 走 SBUS_DECODE() 宏，第一行就是
//          sbus.ch[0] = (sbus_buf[2]<<8) + sbus_buf[1];
//      对比 DBUS 的 (sbus_buf[1]<<8) + sbus_buf[0]，可见**整体右移一字节**。
//
//    本机器人 __RC_TYPE == RC_ET08A（robot_param.h:29），所以默认走 SBUS 分支。
//
//  ET08A → DT7 归一化（照抄 Et08aSbusToRc，remote_control.c:503-525）：
//      ch[0] = +(sb[0] - 1024) / 671 * 660
//      ch[1] = -(sb[1] - 1024) / 671 * 660     ← 有负号
//      ch[2] = +(sb[3] - 1024) / 671 * 660     ← ch2 / ch3 交换
//      ch[3] = +(sb[2] - 1024) / 671 * 660
//      s[0]  = sw_mapping[(sb[5] - 1024) / 670 + 1]
//      s[1]  = sw_mapping[(sb[4] - 1024) / 670 + 1]
//      sw_mapping = {1=上, 3=中, 2=下}
//  ET08A 没有鼠标 / 键盘 / 拨轮，这些字段保持 0。
// =============================================================================
enum class RcProtocol : uint8_t {
    kDbus = 0,       // DT7：18 字节，无起始字节
    kSbusEt08a = 1,  // ET08A / AT9S PRO：25 字节，0x0F 起始
};

struct RcFrame {
    int16_t ch[4]{};          // 已归一化到 ±660（DT7 口径）
    uint8_t s0 = 2, s1 = 2;   // 1=上 3=中 2=下；失效时统一给 2（下档 = 安全档）
    bool valid = false;

    int16_t mouse_x = 0, mouse_y = 0, mouse_z = 0;
    uint8_t mouse_left = 0, mouse_right = 0;
    uint16_t key = 0;
    uint16_t wheel = 0;

    static RcFrame parse(std::span<const std::byte> d, RcProtocol proto) {
        return proto == RcProtocol::kSbusEt08a ? parse_sbus_et08a(d) : parse_dbus(d);
    }

private:
    static uint8_t sw_from(uint32_t raw) {
        static constexpr uint8_t kMap[3] = {1, 3, 2};   // 上 / 中 / 下
        int idx = (static_cast<int>(raw) - 1024) / 670 + 1;
        idx = std::clamp(idx, 0, 2);
        return kMap[idx];
    }

    static bool ch_failsafe(uint16_t raw) {
        return std::abs(static_cast<int>(raw) - 1024) > 660;
    }

    static RcFrame parse_dbus(std::span<const std::byte> d) {
        RcFrame f;
        // ⚠️ 长度必须**精确**等于 18，对齐 C 固件（remote_control.c 的
        //    `this_time_rx_len == RC_FRAME_LENGTH`，RC_FRAME_LENGTH == 18）。
        //
        //    曾经这里只判 `>= 18`：本车实际是 SBUS(25 字节)，一旦 rc_protocol
        //    误填 0，25 字节的 SBUS 帧会**通过**这个长度检查，再被按 DBUS 位域
        //    解成随机摇杆/拨杆，而且 `valid` 还有可能是 true —— 上层拿它当有效
        //    遥控器用（拨杆被解成"上档"就会解锁）。这正是 sentry.yaml 里
        //    "填错会解析出乱跳的摇杆值" 那条警告的真实后果。
        //    改成精确匹配后，协议填错只会让遥控器判为**离线**（安全侧）。
        if (d.size() != 18)
            return f;

        const auto u8 = [&](size_t i) { return std::to_integer<uint8_t>(d[i]); };

        uint64_t head = 0;
        for (int i = 5; i >= 0; --i)
            head = (head << 8) | u8(static_cast<size_t>(i));

        const uint16_t raw[4] = {
            static_cast<uint16_t>((head >> 0) & 0x7FF),
            static_cast<uint16_t>((head >> 11) & 0x7FF),
            static_cast<uint16_t>((head >> 22) & 0x7FF),
            static_cast<uint16_t>((head >> 33) & 0x7FF),
        };
        f.s0 = static_cast<uint8_t>((head >> 44) & 0x3);
        f.s1 = static_cast<uint8_t>((head >> 46) & 0x3);

        bool fs = false;
        for (int i = 0; i < 4; ++i)
            if (ch_failsafe(raw[i]))
                fs = true;
        if (f.s0 == 0 || f.s1 == 0)
            fs = true;
        if (raw[0] == 0 && raw[1] == 0 && raw[2] == 0 && raw[3] == 0)
            fs = true;

        for (int i = 0; i < 4; ++i)
            f.ch[i] = static_cast<int16_t>(raw[i]) - 1024;
        f.valid = !fs;
        if (fs) {
            // 失效 → 摇杆归零 + 拨杆下档（= 安全档），
            // 和 SBUS 分支保持**同一套**默认值。以前这里只改拨杆、不动摇杆，
            // 于是"online=false 但 ch 还是最后一帧的值"，两套协议的兜底语义不一致。
            for (int i = 0; i < 4; ++i)
                f.ch[i] = 0;
            f.s0 = 2;
            f.s1 = 2;
        }

        const auto i16 = [&](size_t i) {
            return static_cast<int16_t>(u8(i) | (u8(i + 1) << 8));
        };
        f.mouse_x = i16(6);
        f.mouse_y = i16(8);
        f.mouse_z = i16(10);
        f.mouse_left = u8(12);
        f.mouse_right = u8(13);
        f.key = static_cast<uint16_t>(u8(14) | (u8(15) << 8));
        f.wheel = static_cast<uint16_t>(u8(16) | (u8(17) << 8));
        return f;
    }

    static RcFrame parse_sbus_et08a(std::span<const std::byte> d) {
        RcFrame f;
        if (d.size() < 25)
            return f;

        // 重同步：正常 payload 一定以 0x0F 开头；否则往后搜
        //
        // librmcs 的 C 板固件是按 IDLE 分帧的（firmware/.../uart/rx_buffer.hpp）：
        // 出现 IDLE 中断就把累积字节整段发上来，否则按 32 字节分片，
        // 所以这里**可能**收到不是从帧首开始的碎片 —— 才需要重同步。
        size_t base = 0;
        const bool resync = std::to_integer<uint8_t>(d[0]) != 0x0F;
        if (resync) {
            base = 1;
            while (base + 25 <= d.size() && std::to_integer<uint8_t>(d[base]) != 0x0F)
                ++base;
            if (base + 25 > d.size())
                return f;
        }

        const auto b = [&](size_t i) {
            return static_cast<uint32_t>(std::to_integer<uint8_t>(d[base + i]));
        };

        // 照抄 remote_control.c:393-410 的 SBUS_DECODE()
        const uint32_t sb0 = ((b(2) << 8) + b(1)) & 0x07FF;
        const uint32_t sb1 = ((b(3) << 5) + (b(2) >> 3)) & 0x07FF;
        const uint32_t sb2 = ((b(5) << 10) + (b(4) << 2) + (b(3) >> 6)) & 0x07FF;
        const uint32_t sb3 = ((b(6) << 7) + (b(5) >> 1)) & 0x07FF;
        const uint32_t sb4 = ((b(7) << 4) + (b(6) >> 4)) & 0x07FF;
        const uint32_t sb5 = ((b(9) << 9) + (b(8) << 1) + (b(7) >> 7)) & 0x07FF;

        // ⚠️ 重同步路径必须比正常路径**更严**：残帧里偶然冒出一个 0x0F、
        //    且第 23 字节恰好是 0，就能凭空拼出一帧"看起来有效"的遥控器数据
        //    （摇杆乱跳、拨杆可能被判成上档 → 解锁）。正常路径已经和 C 固件
        //    逐字节一致，不再加额外门槛（避免把合法帧挡掉、让遥控器掉线）；
        //    重同步路径额外要求 6 个通道原始值都落在合理窗口内。
        if (resync) {
            const auto in_window = [](uint32_t raw) {
                // ET08A 摇杆/拨杆中心 1024、满行程按固件取 ±671；
                // 标准 SBUS 满行程 172..1811（±852）也一并放行（留到 ±912）。
                constexpr int kCenter = 1024;
                constexpr int kMaxSpan = 912;
                return std::abs(static_cast<int>(raw) - kCenter) <= kMaxSpan;
            };
            if (!in_window(sb0) || !in_window(sb1) || !in_window(sb2) ||
                !in_window(sb3) || !in_window(sb4) || !in_window(sb5))
                return f;   // 默认帧：online=false, s=[2,2]（安全档）
        }

        // 标志位 byte 23：ET08A 正常连接时 == 0（ET08A_RC_CONNECTED_FLAG）
        const uint8_t flags = std::to_integer<uint8_t>(d[base + 23]);

        const auto norm = [](uint32_t raw) {
            return static_cast<int16_t>((static_cast<float>(raw) - 1024.0f) / 671.0f * 660.0f);
        };
        f.ch[0] = norm(sb0);
        f.ch[1] = static_cast<int16_t>(-norm(sb1));   // ET08A 的 ch1 方向相反
        f.ch[2] = norm(sb3);                          // ch3 / ch2 交换
        f.ch[3] = norm(sb2);

        f.s0 = sw_from(sb5);
        f.s1 = sw_from(sb4);

        f.valid = (flags == 0);

        if (!f.valid) {   // 失效 → 拨杆给下档（安全档）
            f.s0 = 2;
            f.s1 = 2;
            for (int i = 0; i < 4; ++i)
                f.ch[i] = 0;
        }
        return f;
    }
};

// 一个待发送的 CAN 帧：总线 + 帧 ID + 8 字节数据
struct CanOutFrame {
    uint8_t bus = 1;
    uint32_t can_id = 0;
    std::array<std::byte, 8> data{};
};

class BoardBridgeNode;

// =============================================================================
//  Bridge —— 只负责 librmcs 这一层
//
//  注意 librmcs 的警告：CBoard 构造期间就可能开始回调，所以 Bridge 只持有
//  node 的引用，所有被回调访问的状态都放在 BoardBridgeNode 里（已先构造完）。
// =============================================================================
class Bridge final : public librmcs::board::CBoard::Callback {
public:
    using Spec = librmcs::board::CBoard::Callback::Spec;
    using View = librmcs::board::CBoard::Callback::View;

    explicit Bridge(BoardBridgeNode& node);
    ~Bridge() override = default;

    Bridge(const Bridge&) = delete;
    Bridge& operator=(const Bridge&) = delete;
    Bridge(Bridge&&) = delete;
    Bridge& operator=(Bridge&&) = delete;

    void can_receive_callback(const Spec::Can& can, const View::Can& data) override;
    void uart_receive_callback(const Spec::Uart& uart, const View::Uart& data) override;
    void gpio_digital_read_result_callback(
        const Spec::Gpio& gpio, const View::GpioDigital& data) override;
    void accelerometer_receive_callback(const View::ImuAccelerometer& data) override;
    void gyroscope_receive_callback(const View::ImuGyroscope& data) override;
    void temperature_receive_callback(const View::ImuTemperature& data) override;

    // ⚠️ 注意：librmcs 没有"当前是否连上"的查询接口，board_ 建好之后
    //    即使 USB 拔掉这里也还是 true。所以 connected 只能表示
    //    "桥在本周期内有没有成功发出过下行帧"（见 tx_count_ 的增量判断），
    //    不要把它当成"链路健康"来用。
    [[nodiscard]] bool ready() const { return board_ != nullptr; }

    // 通用帧列表（不再写死"3 帧"，不同车型的电流/电压帧组合不一样）
    void transmit_frames(const std::vector<CanOutFrame>& frames);

    // 往裁判系统串口（C 板 USART1）写数据，UI 绘制用
    void transmit_referee(std::span<const std::byte> data);

    // 往板间通信口（C 板 UART2 / USART3）写数据
    void transmit_uart2(std::span<const std::byte> data);

    // 启动时把 USART1 配成裁判系统波特率
    void configure_referee_uart(uint32_t baudrate);

    // 把相机 Line2 接到的 C 板 GPIO 配成“下降沿 + 板端时间戳捕获”
    void configure_camera_capture(int gpio_channel);

private:
    BoardBridgeNode& node_;
    std::unique_ptr<librmcs::board::CBoard> board_;
};

// =============================================================================
//  BoardBridgeNode
// =============================================================================
class BoardBridgeNode : public rclcpp::Node {
public:
    BoardBridgeNode()
        : Node("sentry_bridge") {
        board_serial_ = declare_parameter<std::string>("board_serial", "");
        rcl_interfaces::msg::ParameterDescriptor layout_descriptor;
        layout_descriptor.read_only = true;
        const auto motor_layout = declare_parameter<std::string>(
            "motor_layout", "sentry", layout_descriptor);
        if (motor_layout != "sentry" && motor_layout != "camera_gimbal")
            throw std::invalid_argument("motor_layout must be sentry or camera_gimbal");
        const bool camera_gimbal = motor_layout == "camera_gimbal";
        const int gimbal_bus = declare_parameter<int>(
            "gimbal_can_bus", camera_gimbal ? 1 : 2, layout_descriptor);
        const int yaw_id = declare_parameter<int>("gimbal_yaw_motor_id", 1, layout_descriptor);
        const int pitch_id = declare_parameter<int>("gimbal_pitch_motor_id", 2, layout_descriptor);
        motor_command_torque_limit_ = declare_parameter<double>(
            "motor_command_torque_limit", camera_gimbal ? 0.02 : 0.0, layout_descriptor);
        if (!std::isfinite(motor_command_torque_limit_) || motor_command_torque_limit_ < 0.0 ||
            (camera_gimbal && (motor_command_torque_limit_ <= 0.0 ||
                               motor_command_torque_limit_ > 2.223)))
            throw std::invalid_argument("invalid motor_command_torque_limit for motor_layout");
        if (camera_gimbal && (board_serial_.empty() || gimbal_bus < 1 || gimbal_bus > 2 ||
                              yaw_id < 1 || yaw_id > 7 || pitch_id < 1 || pitch_id > 7 ||
                              yaw_id == pitch_id))
            throw std::invalid_argument("camera_gimbal requires a board serial and distinct GM6020 IDs");
        transmit_rate_ = declare_parameter<double>("transmit_rate", 500.0);
        status_rate_ = declare_parameter<double>("status_rate", 10.0);
        motor_publish_rate_ = declare_parameter<double>("motor_publish_rate", 250.0);
        command_timeout_ms_ = declare_parameter<double>("command_timeout_ms", 100.0);
        // 遥控器协议：0 = DBUS(DT7, 18 字节)，1 = SBUS(ET08A / AT9S PRO, 25 字节)
        // 本机器人 __RC_TYPE == RC_ET08A，所以默认 1
        rc_protocol_ = static_cast<RcProtocol>(declare_parameter<int>("rc_protocol", 1));

        // ⚠️ 纵深防御：参数也要过一遍有限性/范围校验。
        //    这几个值直接进 1.0/x 和 create_wall_timer()：yaml 里误写成
        //    0 / 负数 / NaN / inf，会得到 inf 周期或直接抛异常 ——
        //    现象是"节点一起来就死"或"完全不发帧"，现场极难定位。
        //    非法值只回退到默认并打 ERROR，不改变任何合法配置的行为。
        validate_parameters();

        camera_exposure_gpio_ = declare_parameter<int>("camera_exposure_gpio", 6);

        motor_pub_ = create_publisher<sentry_msgs::msg::DjiMotorStateArray>(
            "/sentry/motors", rclcpp::SensorDataQoS());
        imu_pub_ = create_publisher<sentry_msgs::msg::ImuSample>(
            "/sentry/imu", rclcpp::SensorDataQoS());
        camera_exposure_pub_ = create_publisher<std_msgs::msg::UInt32>(
            "/sentry/camera_exposure_quarter_us", rclcpp::SensorDataQoS());
        // SensorDataQoS 本身就是 best-effort，且这条路在 I/O 线程上，保持
        rc_pub_ = create_publisher<sentry_msgs::msg::RemoteControl>(
            "/sentry/remote_control", rclcpp::SensorDataQoS());
        status_pub_ = create_publisher<sentry_msgs::msg::BoardStatus>(
            "/sentry/board_status", rclcpp::QoS(1).transient_local());

        // 裁判系统串口透传：原始字节进出，解析交给 referee 节点
        // ⚠️ 这两个 RX 发布是在 librmcs 的 I/O 线程上同步调用的。
        //    用 RELIABLE 时，有订阅者且 ack 慢会阻塞到 max_blocking_time，
        //    期间 USB 的 receive transfer 不会被重新提交 → CAN/IMU/DBUS 一起丢。
        //    改 best-effort 使其不可能阻塞。**这两个发布端不要改成 RELIABLE。**
        referee_rx_pub_ = create_publisher<std_msgs::msg::UInt8MultiArray>(
            "/sentry/referee/rx", rclcpp::QoS(100).best_effort());
        uart2_rx_pub_ = create_publisher<std_msgs::msg::UInt8MultiArray>(
            "/sentry/uart2/rx", rclcpp::QoS(200).best_effort());

        // ⚠️ QoS 兼容性（这里踩过坑，写清楚免得再踩）：
        //    ROS2 的匹配规则是**不对称**的 ——
        //      RELIABLE   订阅 只能匹配 RELIABLE   发布（配 best-effort 发布 =
        //                 永远一帧都收不到，而且不报错）
        //      BEST_EFFORT 订阅 RELIABLE 和 BEST_EFFORT 两种发布**都能匹配**
        //    本仓库里没有任何节点发布 /sentry/uart2/tx（板间通信还没接，
        //    见 docs/RMCS_ALIGNMENT.md 的"板间通信：完全没接"；这条话题现在是
        //    预留给多 C 板车型的透传口），将来外部节点的 QoS 无法预知，
        //    所以取**兼容性最大**的 best_effort：即使对方是 best-effort，
        //    也不会出现"订阅建好了但永远收不到指令"这种最难查的故障。
        //    将来真要做多板链路、并要求不丢帧，**两端同时**改 RELIABLE 即可。
        uart2_tx_sub_ = create_subscription<std_msgs::msg::UInt8MultiArray>(
            "/sentry/uart2/tx", rclcpp::QoS(200).best_effort(),
            [this](std_msgs::msg::UInt8MultiArray::SharedPtr msg) {
                if (!bridge_ || !bridge_->ready() || msg->data.empty())
                    return;
                try {
                    std::span<const std::byte> bytes{
                        reinterpret_cast<const std::byte*>(msg->data.data()),
                        msg->data.size()};
                    bridge_->transmit_uart2(bytes);
                } catch (const std::exception& e) {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                         "UART2 发送失败: %s", e.what());
                }
            });

        referee_tx_sub_ = create_subscription<std_msgs::msg::UInt8MultiArray>(
            "/sentry/referee/tx", rclcpp::QoS(100),
            [this](std_msgs::msg::UInt8MultiArray::SharedPtr msg) {
                if (!bridge_ || !bridge_->ready() || msg->data.empty())
                    return;
                try {
                    std::span<const std::byte> bytes{
                        reinterpret_cast<const std::byte*>(msg->data.data()),
                        msg->data.size()};
                    bridge_->transmit_referee(bytes);
                } catch (const std::exception& e) {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                         "裁判串口发送失败: %s", e.what());
                }
            });

        // 三类控制器各发各的话题，桥统一合并。
        // 这样底盘/云台/射击的节点可以独立启停、独立调参，互不干扰。
        const char* kCmdTopics[] = {
            "/sentry/chassis/motor_commands",
            "/sentry/gimbal/motor_commands",
            "/sentry/shoot/motor_commands",
        };
        for (const char* topic : kCmdTopics) {
            cmd_subs_.push_back(create_subscription<sentry_msgs::msg::MotorCommandArray>(
                topic, rclcpp::QoS(10),
                [this](sentry_msgs::msg::MotorCommandArray::SharedPtr msg) {
                    std::lock_guard lk(cmd_mutex_);
                    std::lock_guard motor_lk(motor_mutex_);
                    const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                               std::chrono::steady_clock::now().time_since_epoch())
                                               .count();
                    for (const auto& c : msg->commands) {
                        const int idx = find_motor_index(c.can_bus, c.motor_type, c.motor_id);
                        if (idx < 0)
                            continue;
                        command_torques_[static_cast<size_t>(idx)].store(
                            c.control_torque, std::memory_order_relaxed);
                        command_stamp_ns_[static_cast<size_t>(idx)].store(
                            now_ns, std::memory_order_relaxed);
                    }
                }));
        }

        // MotorEntry 里含 std::atomic，不可拷贝/移动，
        // 所以先 reserve（保证不触发扩容），再用 emplace_back 原地构造。
        auto layout = make_default_layout();
        if (camera_gimbal) {
            // Keep only the two GM6020 slots; never transmit chassis or feeder frames.
            layout.erase(layout.begin(), layout.end() - 2);
            layout[0].can_bus = layout[1].can_bus = static_cast<uint8_t>(gimbal_bus);
            layout[0].config.id = static_cast<uint8_t>(yaw_id);
            layout[1].config.id = static_cast<uint8_t>(pitch_id);
        }
        motors_.reserve(layout.size());
        for (const auto& slot : layout) {
            motors_.emplace_back();
            auto& e = motors_.back();
            e.name = slot.name;
            e.can_bus = slot.can_bus;
            e.motor.configure(slot.config);
        }
        // 命令值单独存放，避免污染 MotorEntry 的可移动性
        command_torques_ = std::make_unique<std::atomic<double>[]>(motors_.size());
        command_stamp_ns_ = std::make_unique<std::atomic<int64_t>[]>(motors_.size());
        for (size_t i = 0; i < motors_.size(); ++i) {
            command_torques_[i].store(0.0, std::memory_order_relaxed);
            command_stamp_ns_[i].store(0, std::memory_order_relaxed);
        }

        // 布局自检 + 打印（只打日志，不改行为）。见 log_and_validate_layout()。
        log_and_validate_layout();

        tx_timer_ = create_wall_timer(
            std::chrono::duration<double>(1.0 / transmit_rate_),
            [this] { transmit_loop(); });
        status_timer_ = create_wall_timer(
            std::chrono::duration<double>(1.0 / status_rate_),
            [this] { publish_status(); });

        // 电机/IMU 单独跑高频定时器。
        // 原来它们塞在 status_rate(50Hz) 里，而控制器跑 500Hz，
        // 微分项每 10 个周期才更新一次 → 尖峰。C 侧反馈约 1kHz。
        motor_timer_ = create_wall_timer(
            std::chrono::duration<double>(1.0 / motor_publish_rate_),
            [this] {
                publish_motors();
                publish_imu();
            });

        try {
            bridge_ = std::make_unique<Bridge>(*this);
            bridge_->configure_referee_uart(115200);   // 裁判系统 115200 8N1
            RCLCPP_INFO(get_logger(), "RMCS C Board opened (serial_filter='%s')",
                        board_serial_.c_str());
        } catch (const std::exception& e) {
            RCLCPP_FATAL(get_logger(), "打开 RMCS C Board 失败: %s", e.what());
            RCLCPP_FATAL(get_logger(),
                         "检查：1) C 板已烧 librmcs c_board 固件 "
                         "2) lsusb 能看到 a11c:d401 3) 容器有 --privileged 与 -v /dev:/dev");
        }

        RCLCPP_INFO(get_logger(), "sentry_bridge 就绪：%zu 个电机，下行 %.0f Hz",
                    motors_.size(), transmit_rate_);
    }

    // ---- 供 Bridge 回调调用（public，但只在 Bridge 里用）-------------------
    void handle_can(uint8_t bus, const librmcs::data::CanDataView& data);
    void handle_dbus(std::span<const std::byte> payload);
    void handle_referee_rx(std::span<const std::byte> payload);
    void handle_uart2_rx(std::span<const std::byte> payload);
    void handle_camera_exposure(uint32_t timestamp_quarter_us);
    void handle_accel(const librmcs::data::ImuAccelerometerDataView& d);
    void handle_gyro(const librmcs::data::ImuGyroscopeDataView& d);
    void handle_temp(const librmcs::data::ImuTemperatureDataView& d);

    [[nodiscard]] uint64_t rx_count() const { return rx_count_.load(); }
    [[nodiscard]] uint64_t tx_count() const { return tx_count_.load(); }
    void inc_rx() { ++rx_count_; }
    void inc_tx() { ++tx_count_; }
    [[nodiscard]] bool has_board() const { return bridge_ && bridge_->ready(); }

private:
    // -----------------------------------------------------------------------
    // 可移动：不要在这里放 std::atomic（会让整个类型不可移动）
    struct MotorEntry {
        std::string name;
        uint8_t can_bus = 1;
        DjiMotor motor;
        rclcpp::Time last_rx{0, 0, RCL_ROS_TIME};
    };

    struct ImuSnapshot {
        std::array<int16_t, 3> accel{};
        std::array<int16_t, 3> gyro{};
        uint32_t accel_ts = 0;
        uint32_t gyro_ts = 0;
        uint16_t temp_raw = 0;
        bool temp_valid = false;
    };

    // 返回在 motors_ 里的下标，找不到返回 -1
    // 注意：调用方必须**已持有** motor_mutex_
    //
    // ⚠️ 必须用 (bus, type, id) 三元组匹配。
    //    实车 CAN2 上 GM6020 id1/2 与 M3508 id1/2 的 ID 是**重复**的
    //    （C 固件靠控制帧区分：GM6020 走 0x1FF 电压帧、M3508 走 0x200 电流帧）。
    //    只用 (bus, id) 会把云台指令路由到摩擦轮上，云台永远收不到指令。
    [[nodiscard]] int find_motor_index(uint8_t can_bus, uint8_t motor_type, uint8_t id) const {
        for (size_t i = 0; i < motors_.size(); ++i) {
            if (motors_[i].can_bus != can_bus)
                continue;
            if (static_cast<uint8_t>(motors_[i].motor.type()) != motor_type)
                continue;
            if (motors_[i].motor.id() != id)
                continue;
            return static_cast<int>(i);
        }
        return -1;
    }

    // -----------------------------------------------------------------------
    //  参数有限性/范围校验（纵深防御）
    //  只拦"根本不能用"的值（0/负数/NaN/inf/荒谬范围），合法配置一律不动。
    // -----------------------------------------------------------------------
    void validate_parameters() {
        const auto fix = [this](const char* name, double& v, double lo, double hi,
                                double dflt) {
            if (!std::isfinite(v) || v < lo || v > hi) {
                RCLCPP_ERROR(get_logger(),
                             "参数 %s = %g 非法（要求有限值且 %g <= v <= %g），"
                             "已回退到 %g",
                             name, v, lo, hi, dflt);
                v = dflt;
            }
        };
        fix("transmit_rate", transmit_rate_, 1.0, 5000.0, 500.0);
        fix("status_rate", status_rate_, 0.1, 1000.0, 10.0);
        fix("motor_publish_rate", motor_publish_rate_, 1.0, 5000.0, 250.0);
        fix("command_timeout_ms", command_timeout_ms_, 1.0, 10000.0, 100.0);
        command_timeout_ns_ = static_cast<int64_t>(command_timeout_ms_ * 1e6);

        if (rc_protocol_ != RcProtocol::kDbus && rc_protocol_ != RcProtocol::kSbusEt08a) {
            RCLCPP_ERROR(get_logger(),
                         "参数 rc_protocol = %d 非法（0=DBUS/DT7 18B，1=SBUS/ET08A 25B），"
                         "已回退到 1（本车 __RC_TYPE == RC_ET08A）",
                         static_cast<int>(rc_protocol_));
            rc_protocol_ = RcProtocol::kSbusEt08a;
        }
    }

    static const char* motor_type_name(MotorType t) {
        switch (t) {
        case MotorType::kM2006: return "M2006";
        case MotorType::kM3508: return "M3508";
        case MotorType::kGM6020: return "GM6020";
        }
        return "?";
    }

    // -----------------------------------------------------------------------
    //  启动自检：布局表（make_default_layout）到底能不能正确地收发
    //
    //  实车事故史：布局表和实车不一致时**运行时一个错都不报**，只表现成
    //  "某个轴不动 / 指令打到别的电机上 / 反馈是另一路的值"。
    //  所以宁可启动时吵一点，把冲突直接喊出来。只打日志，不改任何行为。
    //
    //  四类冲突（都是这里能静态判定的）：
    //    1. (bus,type,id) 重复          → find_motor_index 永远命中前一个
    //    2. 反馈 CAN ID 重复             → handle_can 把反馈记到前一个电机上
    //    3. 同帧同槽位重复               → 每周期只有后者的指令发得出去
    //    4. 同帧但"帧类型"不同（电压/电流）→ GM6020 id1..4 与 M3508/M2006 id5..8
    //       都用 0x1FF，DJI 协议里同 ID 无法区分，硬件上不允许混接
    // -----------------------------------------------------------------------
    void log_and_validate_layout() {
        for (size_t i = 0; i < motors_.size(); ++i) {
            const auto& a = motors_[i];
            const bool a_voltage = (a.motor.type() == MotorType::kGM6020);
            for (size_t j = i + 1; j < motors_.size(); ++j) {
                const auto& b = motors_[j];
                if (a.can_bus != b.can_bus)
                    continue;
                const bool b_voltage = (b.motor.type() == MotorType::kGM6020);

                if (a.motor.type() == b.motor.type() && a.motor.id() == b.motor.id()) {
                    RCLCPP_ERROR(
                        get_logger(),
                        "布局冲突：%s 与 %s 都是 (CAN%u, type=%u, id=%u) —— "
                        "find_motor_index 只会命中前者，后者永远收不到指令",
                        a.name.c_str(), b.name.c_str(), static_cast<unsigned>(a.can_bus),
                        static_cast<unsigned>(a.motor.type()),
                        static_cast<unsigned>(a.motor.id()));
                }
                if (a.motor.feedback_can_id() == b.motor.feedback_can_id()) {
                    RCLCPP_ERROR(
                        get_logger(),
                        "布局冲突：%s 与 %s 的反馈 CAN ID 都是 0x%03X —— "
                        "handle_can 会把两路反馈都记到前者身上",
                        a.name.c_str(), b.name.c_str(),
                        static_cast<unsigned>(a.motor.feedback_can_id()));
                }
                if (a.motor.control_can_id() == b.motor.control_can_id() &&
                    a.motor.control_slot() == b.motor.control_slot()) {
                    RCLCPP_ERROR(
                        get_logger(),
                        "布局冲突：%s 与 %s 共用控制帧 0x%03X 的第 %d 槽 —— "
                        "每周期只有后者的指令发得出去",
                        a.name.c_str(), b.name.c_str(),
                        static_cast<unsigned>(a.motor.control_can_id()),
                        a.motor.control_slot());
                }
                if (a.motor.control_can_id() == b.motor.control_can_id() &&
                    a_voltage != b_voltage) {
                    RCLCPP_ERROR(
                        get_logger(),
                        "布局冲突：%s（%s）与 %s（%s）共用控制帧 0x%03X，但帧类型不同 —— "
                        "GM6020 走电压帧、M3508/M2006 走电流帧，"
                        "DJI 协议里同 ID 无法区分，硬件上不允许这样混接",
                        a.name.c_str(), a_voltage ? "GM6020" : "M3508/M2006",
                        b.name.c_str(), b_voltage ? "GM6020" : "M3508/M2006",
                        static_cast<unsigned>(a.motor.control_can_id()));
                }
            }
        }

        std::string dump = "电机布局（" + std::to_string(motors_.size()) + " 个）:";
        char line[192];
        for (const auto& m : motors_) {
            std::snprintf(
                line, sizeof(line),
                "\n  %-12s CAN%u %-6s id%u ratio=%-5g %s frame=0x%03X slot=%d "
                "fb=0x%03X %s",
                m.name.c_str(), static_cast<unsigned>(m.can_bus),
                motor_type_name(m.motor.type()), static_cast<unsigned>(m.motor.id()),
                m.motor.ratio(), m.motor.reversed() ? "REV" : "   ",
                static_cast<unsigned>(m.motor.control_can_id()), m.motor.control_slot(),
                static_cast<unsigned>(m.motor.feedback_can_id()),
                m.motor.multi_turn() ? "multi_turn" : "single_turn");
            dump += line;
        }
        RCLCPP_INFO(get_logger(), "%s", dump.c_str());
    }

    void transmit_loop() {
        if (!bridge_ || !bridge_->ready())
            return;

        // 按 (bus, 控制帧 ID) 分组打包。
        // 帧 ID 由电机类型和 ID 决定（见 DjiMotor::control_can_id）：
        //   M3508/M2006 电流帧 0x200(id1-4) / 0x1FF(id5-8)
        //   GM6020      电压帧 0x1FF(id1-4) / 0x2FF(id5-7)
        // 这样 id 5..8 不会被丢掉。
        struct Group {
            uint8_t bus;
            uint32_t can_id;
            std::array<int16_t, 4> slots{0, 0, 0, 0};
        };
        std::vector<Group> groups;

        {
            std::lock_guard lk(motor_mutex_);
            for (size_t i = 0; i < motors_.size(); ++i) {
                const auto& m = motors_[i];
                const int slot = m.motor.control_slot();
                if (slot < 0)
                    continue;
                const uint32_t cid = m.motor.control_can_id();

                size_t gi = groups.size();
                for (size_t k = 0; k < groups.size(); ++k) {
                    if (groups[k].bus == m.can_bus && groups[k].can_id == cid) {
                        gi = k;
                        break;
                    }
                }
                if (gi == groups.size())
                    groups.push_back(Group{m.can_bus, cid, {0, 0, 0, 0}});

                // 指令看门狗：控制节点崩溃 / ROS 卡住 / 网络断时，
                // 不能一直重发最后一帧电流，否则电机会无限期保持最后输出。
                // 超过 command_timeout_ms_ 未收到新指令就写 0。
                const int64_t now_ns =
                    std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::steady_clock::now().time_since_epoch())
                        .count();
                const int64_t age_ns =
                    now_ns - command_stamp_ns_[i].load(std::memory_order_relaxed);
                const bool fresh = age_ns >= 0 && age_ns <= command_timeout_ns_;

                // 三个失效路径，任一命中都输出 0：
                //   1) 指令超时（控制节点挂了）
                //   2) 指令是 NaN（上游拿不到有效值 —— RMCS 的 NaN 约定）
                //   3) 该电机不在布局的合法 ID 范围内
                int16_t cmd = 0;
                if (fresh) {
                    const double torque =
                        command_torques_[i].load(std::memory_order_relaxed);
                    // ⚠️ 必须用 isfinite，不能只判 isnan。
                    // +Inf 会被 std::clamp(Inf, -max, +max) 钳到 +max → 满转矩输出，
                    // 而不是安全归零。
                    if (!std::isfinite(torque)) {
                        any_cmd_nan_ = true;
                    } else {
                        const double limited = motor_command_torque_limit_ > 0.0
                            ? std::clamp(torque, -motor_command_torque_limit_,
                                         motor_command_torque_limit_)
                            : torque;
                        cmd = m.motor.torque_to_raw(limited);   // 内部已按型号限幅
                    }
                } else {
                    any_cmd_timeout_ = true;
                }

                groups[gi].slots[static_cast<size_t>(slot)] = cmd;
            }
        }

        std::vector<CanOutFrame> frames;
        frames.reserve(groups.size());
        for (const auto& g : groups) {
            frames.push_back(CanOutFrame{
                g.bus, g.can_id,
                pack_int16x4(g.slots[0], g.slots[1], g.slots[2], g.slots[3])});
        }

        try {
            bridge_->transmit_frames(frames);
            ++tx_count_;
        } catch (const std::exception& e) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "CAN 发送失败: %s", e.what());
        }
    }
    void publish_status() {
        const auto t = std::chrono::steady_clock::now();
        const double dt = std::chrono::duration<double>(t - last_status_time_).count();
        last_status_time_ = t;

        sentry_msgs::msg::BoardStatus st;
        st.header.stamp = now();

        // ⚠️ connected 必须是"链路还活着"，不能只写 has_board()。
        //    librmcs 没有"是否连上"的查询接口：board_ 建好之后 USB 拔掉它照样非空，
        //    所以老代码在拔线后仍然报 connected=true —— 而 docs/MIGRATION.md 的
        //    "USB 掉线 → connected=false" 就是这么被违背的（现场表现是"看着是好的，
        //    实际上控制节点全程在超时发 0"）。
        //    这里改用**上行数据的活跃度**判定：C 板上的 IMU 是常驻上报的（~1kHz），
        //    所以"连续 kLinkTimeoutMs 一个上行包都没收到"就等于链路断了。
        const uint64_t rx = rx_count_.load();
        if (rx != last_rx_count_)
            last_rx_change_time_ = t;
        const bool link_alive =
            (t - last_rx_change_time_) < std::chrono::milliseconds(kLinkTimeoutMs);
        st.connected = has_board() && link_alive;

        any_cmd_nan_.exchange(false);
        const bool timed_out = any_cmd_timeout_.exchange(false);
        if (timed_out) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                 "指令超时（>%.0f ms 未收到控制指令），已把电机电流置 0",
                                 command_timeout_ms_);
        }
        st.board_serial = board_serial_;
        st.rx_packet_count = static_cast<uint32_t>(rx);
        st.tx_packet_count = static_cast<uint32_t>(tx_count_.load());
        if (dt > 1e-6) {
            st.rx_rate_hz = static_cast<float>((rx - last_rx_count_) / dt);
            st.tx_rate_hz = static_cast<float>((tx_count_.load() - last_tx_count_) / dt);
        }
        last_rx_count_ = rx;
        last_tx_count_ = tx_count_.load();
        status_pub_->publish(st);
    }

    void publish_motors() {
        // ⚠️ 不要用 dirty 标志做发布门控。
        //
        // 曾经这里是 `if (!motor_dirty_.exchange(false)) return;`。
        // 后果：如果**所有**电机反馈同时静默（CAN RX 硬件挂死 / USB IN 停 /
        // 上位机收不到帧），dirty 永远不会置位 → 一条消息都不发 →
        // 控制器一直持有最后一次 online=true 的反馈，**在冻结数据上继续闭环**，
        // 误差不衰减 → 满转矩持续输出。
        //
        // 改成固定频率无条件发布（250Hz），反馈静默时 online=false / NaN 会照常发出去，
        // 控制器就能看到"反馈没了"。
        motor_dirty_.store(false, std::memory_order_relaxed);

        // 锁内只做快照，publish 放到锁外。
        // 否则 DDS 反压会阻塞 librmcs 的 CAN 回调线程。
        sentry_msgs::msg::DjiMotorStateArray msg;
        msg.header.stamp = now();
        {
            std::lock_guard lk(motor_mutex_);
            msg.motors.reserve(motors_.size());
            const float nan = std::numeric_limits<float>::quiet_NaN();
            for (const auto& m : motors_) {
                sentry_msgs::msg::DjiMotorState s;
                s.can_bus = m.can_bus;
                s.motor_id = m.motor.id();
                s.motor_type = static_cast<uint8_t>(m.motor.type());
                s.raw_ecd = m.motor.raw_ecd();
                s.raw_rpm = m.motor.raw_rpm();
                s.raw_current = m.motor.raw_current();

                const bool online =
                    m.motor.valid() && (now() - m.last_rx).seconds() < motor_offline_sec_;
                s.online = online;

                // ⚠️ RMCS 的 NaN 约定：反馈无效时输出 NaN，而不是 0。
                //    这样"忘记判断 online"的控制器也不会基于假反馈闭环 ——
                //    NaN 会一路传播，最后在电机层变成 0 电流。
                if (online) {
                    s.angle = static_cast<float>(m.motor.angle());
                    s.velocity = static_cast<float>(m.motor.velocity());
                    s.torque = static_cast<float>(m.motor.torque());
                    s.temperature = m.motor.temperature();
                } else {
                    s.angle = nan;
                    s.velocity = nan;
                    s.torque = nan;
                    s.temperature = 0;
                }
                msg.motors.push_back(s);
            }
        }
        motor_pub_->publish(msg);
    }
    void publish_imu() {
        ImuSnapshot snap;
        {
            std::lock_guard lk(imu_mutex_);
            if (!imu_dirty_.exchange(false))
                return;
            snap = imu_;
        }
        sentry_msgs::msg::ImuSample msg;
        msg.header.stamp = now();
        for (size_t i = 0; i < 3; ++i) {
            msg.accel_raw[i] = snap.accel[i];
            msg.gyro_raw[i] = snap.gyro[i];
        }
        msg.accel_timestamp_quarter_us = snap.accel_ts;
        msg.gyro_timestamp_quarter_us = snap.gyro_ts;
        msg.temperature_raw = snap.temp_raw;
        msg.temperature_valid = snap.temp_valid;
        imu_pub_->publish(msg);
    }

    void publish_rc(const RcFrame& f) {
        sentry_msgs::msg::RemoteControl msg;
        msg.online = f.valid;
        for (size_t i = 0; i < 4; ++i)
            msg.ch[i] = f.ch[i];
        msg.s[0] = static_cast<int8_t>(f.s0);
        msg.s[1] = static_cast<int8_t>(f.s1);
        msg.mouse_x = f.mouse_x;
        msg.mouse_y = f.mouse_y;
        msg.mouse_z = f.mouse_z;
        msg.mouse_left = f.mouse_left;
        msg.mouse_right = f.mouse_right;
        msg.key = f.key;
        msg.wheel = f.wheel;
        rc_pub_->publish(msg);
    }

    friend class Bridge;

    std::string board_serial_;
    double motor_command_torque_limit_ = 0.0;
    int camera_exposure_gpio_ = 6;
    double transmit_rate_ = 500.0;
    double status_rate_ = 10.0;
    double motor_publish_rate_ = 250.0;
    double command_timeout_ms_ = 100.0;
    double motor_offline_sec_ = 0.1;   // 超过这么久没收到反馈就判离线
    RcProtocol rc_protocol_ = RcProtocol::kSbusEt08a;   // 0=DBUS 1=SBUS(ET08A)
    int64_t command_timeout_ns_ = 100'000'000;
    std::atomic<bool> any_cmd_timeout_{false};
    std::atomic<bool> any_cmd_nan_{false};

    std::vector<MotorEntry> motors_;
    std::unique_ptr<std::atomic<double>[]> command_torques_;
    std::unique_ptr<std::atomic<int64_t>[]> command_stamp_ns_;

    std::mutex cmd_mutex_;    // 保护 command_torques_
    mutable std::mutex motor_mutex_;  // 保护 motors_（librmcs 回调线程 vs ROS 定时器）
    std::mutex imu_mutex_;
    ImuSnapshot imu_;
    std::atomic<bool> imu_dirty_{false};
    std::atomic<bool> motor_dirty_{false};

    std::atomic<uint64_t> rx_count_{0};
    std::atomic<uint64_t> tx_count_{0};
    uint64_t last_rx_count_ = 0;
    uint64_t last_tx_count_ = 0;
    std::chrono::steady_clock::time_point last_status_time_{std::chrono::steady_clock::now()};

    // 上行数据存活窗口：超过这么久没收到任何上行包 → 认为 USB/链路已断（见 publish_status）
    static constexpr int64_t kLinkTimeoutMs = 500;
    std::chrono::steady_clock::time_point last_rx_change_time_{
        std::chrono::steady_clock::now()};

    rclcpp::Publisher<sentry_msgs::msg::DjiMotorStateArray>::SharedPtr motor_pub_;
    rclcpp::Publisher<sentry_msgs::msg::ImuSample>::SharedPtr imu_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr camera_exposure_pub_;
    rclcpp::Publisher<sentry_msgs::msg::RemoteControl>::SharedPtr rc_pub_;
    rclcpp::Publisher<sentry_msgs::msg::BoardStatus>::SharedPtr status_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr referee_rx_pub_;
    rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr referee_tx_sub_;
    rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr uart2_rx_pub_;
    rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr uart2_tx_sub_;
    std::vector<rclcpp::Subscription<sentry_msgs::msg::MotorCommandArray>::SharedPtr> cmd_subs_;
    rclcpp::TimerBase::SharedPtr tx_timer_;
    rclcpp::TimerBase::SharedPtr status_timer_;
    rclcpp::TimerBase::SharedPtr motor_timer_;

    // 最后构造：构造期间就会回调
    std::unique_ptr<Bridge> bridge_;
};

// =============================================================================
//  Bridge 实现
// =============================================================================
Bridge::Bridge(BoardBridgeNode& node)
    : node_(node)
    , board_(std::make_unique<librmcs::board::CBoard>(*this, node.board_serial_)) {
    configure_camera_capture(node.camera_exposure_gpio_);
}

// ⚠️ 这 5 个回调运行在 **librmcs 的 libusb 事件线程**上，而那条线程入口
//    （librmcs host/src/transport/usb/usb.cpp 的 handle_events()）**没有 try/catch**。
//    我们的下游会抛异常（rclcpp::Publisher::publish 失败会抛 RCLError、
//    msg.data.resize() 会抛 bad_alloc）。异常从 std::thread 入口逃出 = std::terminate() = abort，
//    而且**不执行任何析构**。
//
//    所以这里必须兜住所有异常、绝不 rethrow。
//    这是整个桥唯一能覆盖所有下游异常的位置（librmcs 的 final 转发层在我们下游）。
//
//    ⚠️ 连**错误日志本身**也必须兜住：节点在收尾（rclcpp::shutdown()）期间
//       logging 也可能抛 RCLError，而此时已经在 catch 块里，
//       再抛出去就又回到"异常穿过线程入口 → std::terminate"的老路。
#define SENTRY_BRIDGE_CALLBACK_GUARD(body)                                                  \
    try {                                                                                   \
        body                                                                                \
    } catch (const std::exception& e) {                                                     \
        try {                                                                               \
            RCLCPP_ERROR_THROTTLE(                                                          \
                node_.get_logger(), *node_.get_clock(), 2000,                               \
                "[bridge] 回调抛异常（已吞掉，防止 I/O 线程 terminate）: %s", e.what());     \
        } catch (...) {                                                                     \
        }                                                                                   \
    } catch (...) {                                                                         \
        try {                                                                               \
            RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,             \
                                  "[bridge] 回调抛非 std 异常（已吞掉）");                    \
        } catch (...) {                                                                     \
        }                                                                                   \
    }

void Bridge::can_receive_callback(const Spec::Can& can, const View::Can& data) {
    SENTRY_BRIDGE_CALLBACK_GUARD({
        const uint8_t bus = (can == Spec::kCans.kCan1) ? 1 : 2;
        node_.handle_can(bus, data);
    })
}

void Bridge::uart_receive_callback(const Spec::Uart& uart, const View::Uart& data) {
    SENTRY_BRIDGE_CALLBACK_GUARD({
        if (uart == Spec::kUarts.kDbus) {
            node_.handle_dbus(data.uart_data);
        } else if (uart == Spec::kUarts.kUart1) {
            // C 板 USART1 = 裁判系统；原始字节直接转给 referee 节点解析
            node_.handle_referee_rx(data.uart_data);
        } else if (uart == Spec::kUarts.kUart2) {
            // C 板 USART3（丝印 UART2，4pin 口）= 板间通信。
            // 多 C 板车型（工程 3 板 / 平衡 2 板）靠这个口互联。
            node_.handle_uart2_rx(data.uart_data);
        }
    })
}

void Bridge::gpio_digital_read_result_callback(
    const Spec::Gpio& gpio, const View::GpioDigital& data) {
    SENTRY_BRIDGE_CALLBACK_GUARD({
        if (static_cast<int>(gpio.channel_index) != node_.camera_exposure_gpio_)
            return;
        if (!data.timestamp_quarter_us)
            return;
        if (data.high)
            return;   // 只消费下降沿，和 RMCS 固件的曝光中点定义保持一致
        node_.handle_camera_exposure(*data.timestamp_quarter_us);
    })
}

void Bridge::accelerometer_receive_callback(const View::ImuAccelerometer& data) {
    SENTRY_BRIDGE_CALLBACK_GUARD({ node_.handle_accel(data); })
}
void Bridge::gyroscope_receive_callback(const View::ImuGyroscope& data) {
    SENTRY_BRIDGE_CALLBACK_GUARD({ node_.handle_gyro(data); })
}
void Bridge::temperature_receive_callback(const View::ImuTemperature& data) {
    SENTRY_BRIDGE_CALLBACK_GUARD({ node_.handle_temp(data); })
}

void Bridge::configure_camera_capture(int gpio_channel) {
    if (!board_)
        return;
    if (gpio_channel < 0 || gpio_channel >= static_cast<int>(Spec::kGpios.size())) {
        RCLCPP_ERROR_THROTTLE(
            node_.get_logger(), *node_.get_clock(), 5000,
            "camera_exposure_gpio=%d 非法，C 板只有 %zu 路 GPIO；硬件同步保持关闭",
            gpio_channel, Spec::kGpios.size());
        return;
    }

    const auto& gpio = Spec::kGpios[static_cast<std::size_t>(gpio_channel)];
    board_->start_transmit().gpio_digital_read(
        gpio, {
                  .period_ms = 0,
                  .asap = false,
                  .rising_edge = false,
                  .falling_edge = true,
                  .capture_timestamp = true,
                  .pull = librmcs::data::GpioPull::kUp,
              });
    RCLCPP_INFO(
        node_.get_logger(), "相机曝光捕获已配置：C 板 GPIO channel=%d，下降沿+板端时间戳",
        gpio_channel);
}

void Bridge::transmit_frames(const std::vector<CanOutFrame>& frames) {
    if (!board_)
        return;
    const auto& cans = Spec::kCans;
    // builder 在析构时真正把这一批发出去
    auto builder = board_->start_transmit();
    for (const auto& f : frames) {
        const auto& desc = (f.bus == 1) ? cans.kCan1 : cans.kCan2;
        builder.can_transmit(
            desc, librmcs::data::CanDataView{.can_id = f.can_id, .can_data = f.data});
    }
}

void Bridge::transmit_referee(std::span<const std::byte> data) {
    if (!board_)
        return;
    auto builder = board_->start_transmit();
    builder.uart_transmit(Spec::kUarts.kUart1,
                          librmcs::data::UartDataView{.uart_data = data});
}

void Bridge::transmit_uart2(std::span<const std::byte> data) {
    if (!board_)
        return;
    auto builder = board_->start_transmit();
    builder.uart_transmit(Spec::kUarts.kUart2,
                          librmcs::data::UartDataView{.uart_data = data});
}

void Bridge::configure_referee_uart(uint32_t baudrate) {
    if (!board_)
        return;
    auto builder = board_->start_transmit();
    builder.uart_config(Spec::kUarts.kUart1,
                        librmcs::data::UartConfigView{.baudrate = baudrate});
}

// =============================================================================
//  BoardBridgeNode 的回调落地
// =============================================================================
void BoardBridgeNode::handle_can(uint8_t bus, const librmcs::data::CanDataView& data) {
    ++rx_count_;
    if (data.can_data.size() < 8)
        return;

    const uint32_t id = data.can_id;
    const std::span<const std::byte, 8> payload{data.can_data.data(), 8};

    // ⚠️ 必须按【电机类型】反查，不能按 CAN ID 落在哪个区间来猜类型。
    //
    //   M2006 / M3508 反馈 ID = 0x200 + id   （0x201..0x208）
    //   GM6020        反馈 ID = 0x204 + id   （0x205..0x20B）
    //
    // 两个区间在 0x205..0x208 上**重叠**。哨兵的云台 yaw/pitch 是 GM6020 id=1/2
    // → 反馈 ID 0x205/0x206，正好也落在 M3508 的区间里。如果先判"ID 在 0x201..0x208
    // 就算 M3508"，GM6020 会被当成不存在的 M3508 id5/id6 而丢掉。
    //
    // 原 StandardRobotpp 就是按类型分发的（application/robot_cmd/CAN_receive.c:468-481）：
    //   case DJI_M2006: case DJI_M3508: get(id - 1);
    //   case DJI_M6020:                 get(id + 3);
    // 同一 CAN 上可能出现同 ID 的不同类型电机（如 GM6020 id1 与 M3508 id5
    // 的反馈 ID 都是 0x205）。布局里每个 (bus, type, id) 是唯一的，
    // 所以按 recv_id 匹配之后，理论上只会命中一个；这里仍然逐个比对，
    // 不做"区间猜测"。
    std::lock_guard lk(motor_mutex_);
    for (auto& m : motors_) {
        if (m.can_bus != bus)
            continue;
        if (m.motor.feedback_can_id() != id)
            continue;
        m.motor.update_from_can(payload);
        m.last_rx = now();
        motor_dirty_ = true;
        return;
    }
}

void BoardBridgeNode::handle_dbus(std::span<const std::byte> payload) {
    // 帧长比配置的协议还短 → 一定是 rc_protocol 填错了（或者接收机没在发）。
    // 这种情况解析结果必然是"离线"，喊一声省得再靠猜。
    // 注意只判"更短"：librmcs 的 C 板固件按 32 字节分片，正常帧长也可能 >25。
    const size_t least = (rc_protocol_ == RcProtocol::kSbusEt08a) ? 25u : 18u;
    if (payload.size() < least) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "遥控器帧过短：收到 %zu 字节，rc_protocol=%d 至少需要 %zu 字节"
            "（0=DBUS/DT7 18B，1=SBUS/ET08A 25B —— 本车是 ET08A，应为 1）",
            payload.size(), static_cast<int>(rc_protocol_), least);
    }

    // 协议可配置：0 = DBUS(DT7, 18B)，1 = SBUS(ET08A/AT9S, 25B)
    publish_rc(RcFrame::parse(payload, rc_protocol_));
}

void BoardBridgeNode::handle_referee_rx(std::span<const std::byte> payload) {
    if (payload.empty() || !referee_rx_pub_)
        return;
    std_msgs::msg::UInt8MultiArray msg;
    msg.data.resize(payload.size());
    for (size_t i = 0; i < payload.size(); ++i)
        msg.data[i] = std::to_integer<uint8_t>(payload[i]);
    referee_rx_pub_->publish(msg);
}

void BoardBridgeNode::handle_uart2_rx(std::span<const std::byte> payload) {
    if (payload.empty() || !uart2_rx_pub_)
        return;
    std_msgs::msg::UInt8MultiArray msg;
    msg.data.resize(payload.size());
    for (size_t i = 0; i < payload.size(); ++i)
        msg.data[i] = std::to_integer<uint8_t>(payload[i]);
    uart2_rx_pub_->publish(msg);
}

void BoardBridgeNode::handle_camera_exposure(uint32_t timestamp_quarter_us) {
    if (!camera_exposure_pub_)
        return;
    std_msgs::msg::UInt32 msg;
    msg.data = timestamp_quarter_us;
    camera_exposure_pub_->publish(msg);
}

void BoardBridgeNode::handle_accel(const librmcs::data::ImuAccelerometerDataView& d) {
    std::lock_guard lk(imu_mutex_);
    imu_.accel = {d.x, d.y, d.z};
    imu_.accel_ts = d.timestamp_quarter_us;
    imu_dirty_ = true;
}

void BoardBridgeNode::handle_gyro(const librmcs::data::ImuGyroscopeDataView& d) {
    std::lock_guard lk(imu_mutex_);
    imu_.gyro = {d.x, d.y, d.z};
    imu_.gyro_ts = d.timestamp_quarter_us;
    imu_dirty_ = true;
}

void BoardBridgeNode::handle_temp(const librmcs::data::ImuTemperatureDataView& d) {
    std::lock_guard lk(imu_mutex_);
    imu_.temp_raw = d.raw_register_value;
    imu_.temp_valid = true;
    imu_dirty_ = true;
}

}  // namespace sentry_bridge

// =============================================================================
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<sentry_bridge::BoardBridgeNode>());
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("sentry_bridge"), "fatal: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
