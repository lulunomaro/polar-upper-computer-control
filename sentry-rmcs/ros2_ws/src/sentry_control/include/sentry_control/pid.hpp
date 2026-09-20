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
        double max_iout = 0.0;    // 积分限幅（绝对值），<=0 表示不限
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
        if (dt <= 0.0 || !std::isfinite(dt))
            return out_;

        const double p = g_.kp * error;

        // ⚠️ 不乘 dt。
        // 原 StandardRobotpp 的 pid.c:78 是
        //     pid->Iout += pid->Ki * pid->error[0];
        // 即"每周期累加"，**不含时间量纲**。
        // 如果这里乘 dt（500Hz → 乘 0.002），所有从 C 照抄来的 Ki 都会弱 500 倍，
        // 表现为稳态有静差。这和微分项是同一个坑，必须一致处理。
        integral_ += g_.ki * error;
        if (g_.max_iout > 0.0)
            integral_ = std::clamp(integral_, -g_.max_iout, g_.max_iout);

        double deriv = 0.0;
        if (initialized_ && g_.kd != 0.0) {
            // ⚠️ 不除 dt。
            // 原 StandardRobotpp 的 pid.c:82-83（N=0 时）是
            //     Dbuf[0] = error[0] - error[1];
            //     Dout    = Kd * Dbuf[0];
            // 即 D = Kd·Δe，**每周期差分，不含时间量纲**。
            // 如果这里除 dt（500Hz → 乘 500），所有从 C 照抄来的 Kd 都会被放大 500 倍。
            const double raw = g_.kd * (error - last_error_);
            if (g_.d_cutoff_hz > 0.0) {
                const double rc = 1.0 / (2.0 * M_PI * g_.d_cutoff_hz);
                const double alpha = dt / (rc + dt);
                deriv = last_deriv_ + alpha * (raw - last_deriv_);
            } else {
                deriv = raw;
            }
            last_deriv_ = deriv;
        }

        out_ = p + integral_ + deriv;
        if (g_.max_out > 0.0)
            out_ = std::clamp(out_, -g_.max_out, g_.max_out);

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