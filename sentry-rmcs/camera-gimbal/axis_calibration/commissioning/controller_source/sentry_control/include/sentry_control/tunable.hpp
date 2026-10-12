#pragma once

#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>

#include <sentry_msgs/msg/loop_response.hpp>
#include <sentry_msgs/msg/loop_signal.hpp>

namespace sentry_control {

// =============================================================================
//  ParamBridge —— 让参数**真正**热更新
//
//  为什么需要它：
//    rclcpp 的 declare_parameter 只在启动时读一次。之后 ros2 param set
//    会"成功"（值确实变了），但节点内部缓存的增益不会跟着变 ——
//    静默失效，调参时最坑。
//
//    这个类注册 on_set_parameters_callback，任何一次 param set 都会
//    立刻回调到对应的 setter 上。
// =============================================================================
class ParamBridge {
public:
    using Handler = std::function<void(const rclcpp::Parameter&)>;

    explicit ParamBridge(rclcpp::Node* node) : node_(node) {}

    // 注册：参数名 -> 生效回调
    void on(const std::string& name, Handler h) { handlers_[name] = std::move(h); }

    // 在构造函数末尾调用
    void install() {
        callback_ = node_->add_on_set_parameters_callback(
            [this](const std::vector<rclcpp::Parameter>& params) {
                rcl_interfaces::msg::SetParametersResult r;
                r.successful = true;
                for (const auto& p : params) {
                    const auto it = handlers_.find(p.get_name());
                    if (it == handlers_.end()) {
                        // 未注册的参数（比如 launch 传进来的）放行，但不生效
                        continue;
                    }
                    try {
                        it->second(p);
                    } catch (const std::exception& e) {
                        r.successful = false;
                        r.reason = std::string{"参数 "} + p.get_name() + " 应用失败: " + e.what();
                        return r;
                    }
                }
                return r;
            });
    }

private:
    rclcpp::Node* node_;
    std::map<std::string, Handler> handlers_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr callback_;
};

// =============================================================================
//  LoopTester —— 测试信号注入 + 响应上报
//
//  工作方式：
//    - 订阅 /sentry/test/loop_signal。当 enable=true 且 loop 命中本节点的环时，
//      该环的目标值被替换成注入信号。
//    - 在每个控制周期把 (setpoint, feedback, output) 发到
//      /sentry/test/loop_response，供 sentry_tuner 记录成 CSV。
//
//  安全性：
//    - 默认 enable=false，不注入时完全是正常控制路径
//    - 注入的值会被控制器自己的限幅钳住（例如云台角度限位、电流限幅）
//    - tuner 侧还有"看门狗"：超过 timeout 不发信号就自动关掉注入
// =============================================================================
class LoopTester {
public:
    void init(rclcpp::Node* node, const std::string& node_tag) {
        node_ = node;
        node_tag_ = node_tag;

        // best-effort：调参数据丢几帧无所谓，但不能让 RELIABLE 的 ack 等待
        // 阻塞控制回调（publish 是在控制循环里调用的）
        response_pub_ = node_->create_publisher<sentry_msgs::msg::LoopResponse>(
            "/sentry/test/loop_response", rclcpp::QoS(200).best_effort());

        signal_sub_ = node_->create_subscription<sentry_msgs::msg::LoopSignal>(
            "/sentry/test/loop_signal", rclcpp::QoS(10),
            [this](sentry_msgs::msg::LoopSignal::SharedPtr m) {
                std::lock_guard lk(mutex_);
                // ⚠️ signal 是**绝对 setpoint**（角度环 = rad，速度环 = rad/s），
                //    并且会被控制器自己的限幅 / 力矩变化率限制钳住。
                //    但 NaN / Inf / 荒谬大的值必须先在这里挡掉：
                //      - NaN 会污染参考角（slew 若把 NaN 折成 0，
                //        就等于"命令云台转回正前方"）
                //      - 1e30 这类有限值会让参考角一路顶到限位并粘住
                const bool sane =
                    std::isfinite(m->signal) && std::abs(m->signal) <= kMaxAbsSignal;
                if (m->enable && !m->loop.empty() && !sane) {
                    RCLCPP_WARN(node_->get_logger(),
                                "[tuner] 拒绝非法注入值 %.4g (loop=%s)，注入保持关闭",
                                static_cast<double>(m->signal), m->loop.c_str());
                }
                active_ = m->enable && !m->loop.empty() && sane;
                loop_ = m->loop;
                signal_ = sane ? static_cast<double>(m->signal) : 0.0;
                last_rx_ = node_->now();
                // 收到注入信号才打开上报（原来是常量 true，
                // 导致三个节点平时也在发 ~9000 条/秒，调参时会拖垮控制周期）
                if (active_)
                    used_ = true;
                reporting_ = active_;
            });
    }

    // 某个环现在是否正在被注入
    [[nodiscard]] bool injecting(const std::string& loop) const {
        std::lock_guard lk(mutex_);
        return active_ && loop_ == loop;
    }

    // 取注入值；不在注入就返回 fallback
    [[nodiscard]] double value(const std::string& loop, double fallback) const {
        std::lock_guard lk(mutex_);
        if (!active_ || loop_ != loop)
            return fallback;
        return signal_;
    }

    // 安全看门狗：调用方每周期调一次，超时自动关掉注入
    void check_watchdog(double timeout_sec = 1.0) {
        std::lock_guard lk(mutex_);
        if (!active_)
            return;
        if ((node_->now() - last_rx_).seconds() > timeout_sec) {
            active_ = false;
            reporting_ = false;   // 注入停了就停止上报
            RCLCPP_WARN(node_->get_logger(),
                        "[tuner] 注入信号超时，已自动关闭（安全保护）");
        }
    }

    void publish(const std::string& loop, double setpoint, double feedback, double output) {
        sentry_msgs::msg::LoopResponse m;
        {
            std::lock_guard lk(mutex_);
            if (!reporting_)
                return;
            m.header.stamp = node_->now();
            m.loop = loop;
            m.setpoint = static_cast<float>(setpoint);
            m.feedback = static_cast<float>(feedback);
            m.output = static_cast<float>(output);
            m.error = static_cast<float>(setpoint - feedback);
        }
        // ⚠️ publish 放在锁**外**：这是从控制循环 1kHz 调用的，
        //    不能因为订阅回调持锁而阻塞控制周期。
        response_pub_->publish(m);
    }

    [[nodiscard]] bool ever_used() const {
        std::lock_guard lk(mutex_);
        return used_;
    }

private:
    // 注入值的绝对值上限（rad / rad/s）。超过这个量级一定是发错了，
    // 与其让它顶到机械限位，不如直接拒绝。
    static constexpr double kMaxAbsSignal = 1.0e4;

    rclcpp::Node* node_ = nullptr;
    std::string node_tag_;

    mutable std::mutex mutex_;
    bool active_ = false;
    std::string loop_;
    double signal_ = 0.0;
    rclcpp::Time last_rx_{0, 0, RCL_ROS_TIME};

    bool reporting_ = false;   // 只有正在注入时才上报（由 mutex_ 保护）
    bool used_ = false;        // 历史上是否被用过（由 mutex_ 保护）

    rclcpp::Publisher<sentry_msgs::msg::LoopResponse>::SharedPtr response_pub_;
    rclcpp::Subscription<sentry_msgs::msg::LoopSignal>::SharedPtr signal_sub_;
};

}  // namespace sentry_control