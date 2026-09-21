#pragma once

#include <algorithm>
#include <cmath>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace sentry_control {

// -----------------------------------------------------------------------------
// 位置式 PID（对应 StandardRobotpp 的 pid.c）
//
// 和原实现的差别：
//   - 原版用固定长度微分缓冲做不完全微分，这里用一阶低通对微分滤波
//   - 增益、限幅全部来自参数（yaml），不再编译期宏
// -----------------------------------------------------------------------------
class Pid {
public:
    struct Gains {
        double kp = 0.0;
        double ki = 0.0;
        double kd = 0.0;
        double max_out = 0.0;     // 输出限幅（绝对值），<=0 表示不限
        double max_iout = 0.0;    // 积分限幅（绝对值）; <=0 = 关闭积分项
        double d_cutoff_hz = 0.0; // 微分低通截止频率，<=0 表示不滤波
    };

    Pid() = default;
    explicit Pid(const Gains& g) { set_gains(g); }

    void set_gains(const Gains& g) { g_ = g; }

    void reset() {
        integral_ = 0.0;
        last_error_ = 0.0;
        last_deriv_ = 0.0;
        out_ = 0.0;
        initialized_ = false;
    }

    // 标准形式：给目标 set 和反馈 fdb
    double calc(double set, double fdb, double dt) {
        return calc_error(set - fdb, dt);
    }

    // 直接给误差
    double calc_error(double error, double dt) {
        // 非有限输入绝不允许进入 clamp：std::clamp(+Inf, -max, max)
        // 会变成 +max，反而生成满输出。任何脏输入都按“本周期零输出”处理。
        if (!std::isfinite(error) || !std::isfinite(dt) || dt <= 0.0 ||
            !std::isfinite(g_.kp) || !std::isfinite(g_.ki) ||
            !std::isfinite(g_.kd) || !std::isfinite(g_.max_out) ||
            !std::isfinite(g_.max_iout) || !std::isfinite(g_.d_cutoff_hz) || g_.max_out <= 0.0) {
            reset();
            return 0.0;
        }

        const double p = g_.kp * error;

        double deriv = 0.0;
        if (initialized_ && g_.kd != 0.0) {
            // 保持原 C 的“每周期差分”，不除以 dt。
            const double raw = g_.kd * (error - last_error_);
            if (std::isfinite(raw)) {
                if (g_.d_cutoff_hz > 0.0) {
                    const double rc = 1.0 / (2.0 * M_PI * g_.d_cutoff_hz);
                    const double alpha = dt / (rc + dt);
                    // ⚠️ 一阶低通的**状态必须回写**（last_deriv_ = deriv）。
                    //    漏掉这一句时 deriv 恒等于 alpha*raw，D 项被静默衰减成
                    //    alpha 倍（1kHz / 50Hz 截止 -> 只剩 24%），"低通"退化成一个
                    //    不明所以的增益；而且与原 C 的差分（直流增益为 1）不再等价。
                    deriv = last_deriv_ + alpha * (raw - last_deriv_);
                    last_deriv_ = deriv;
                } else {
                    deriv = raw;
                    last_deriv_ = raw;
                }
            } else {
                // D 差分出现脏值：不要让滤波状态跟着坏掉
                last_deriv_ = 0.0;
            }
        } else {
            // kd == 0 或尚未初始化：保持滤波状态干净，避免恢复时用陈旧状态
            last_deriv_ = 0.0;
        }

        // 原 C 的 max_iout <= 0 表示积分限幅为 0（不是无限积分）。
        double next_integral = integral_ + g_.ki * error;
        if (!std::isfinite(next_integral))
            next_integral = 0.0;
        if (g_.max_iout > 0.0)
            next_integral = std::clamp(next_integral, -g_.max_iout, g_.max_iout);
        else
            next_integral = 0.0;

        const double unclamped = p + next_integral + deriv;
        if (!std::isfinite(unclamped)) {
            reset();
            return 0.0;
        }

        double out = std::clamp(unclamped, -g_.max_out, g_.max_out);
        const bool pushing_further =
            (unclamped > g_.max_out && error > 0.0) ||
            (unclamped < -g_.max_out && error < 0.0);
        // 条件积分：饱和且误差继续把输出推向同一方向时，不再继续积累。
        if (!pushing_further)
            integral_ = next_integral;

        out_ = out;
        last_error_ = error;
        initialized_ = true;
        return out_;
    }

    [[nodiscard]] double out() const { return out_; }
    [[nodiscard]] double integral() const { return integral_; }

private:
    Gains g_{};
    double integral_ = 0.0;
    double last_error_ = 0.0;
    double last_deriv_ = 0.0;
    double out_ = 0.0;
    bool initialized_ = false;
};

}  // namespace sentry_control