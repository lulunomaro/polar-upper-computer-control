#pragma once

#include <array>
#include <cmath>

namespace sentry_control {

// -----------------------------------------------------------------------------
// 四轮全向/麦轮底盘运动学
//
// 逆解公式来自实车 StandardRobotpp/application/chassis/chassis_omni.c
// 的 ChassisConsole()：
//
//   wheel_i = ((±vx ± vy)/sqrt(2) - L*wz) / R * ratio     ← 原式（转子侧）
//
// 这里改成**输出端**口径（去掉 ratio），原因是：
//   sentry_bridge 的 DjiMotor 把反馈统一折算到输出端 SI 单位
//   （angle[rad] / velocity[rad/s] / torque[N·m]），
//   控制器必须和它同口径，否则就是当初那个"差 14 倍"的 bug。
//
//   ratio 只存在于 DjiMotor 内部（raw ↔ 输出端）。
//
// 输入：车体系速度 vx[m/s] vy[m/s] wz[rad/s]
// 输出：四个轮子的**输出端**角速度 [rad/s]
// -----------------------------------------------------------------------------
struct OmniGeometry {
    double wheel_radius = 0.08;           // WHEEL_RADIUS
    double wheel_center_distance = 0.295; // WHEEL_CENTER_DISTANCE
    double reduction_ratio = 14.0;        // 仅用于说明，不参与换算

    [[nodiscard]] std::array<double, 4> inverse(
        double vx, double vy, double wz) const {
        constexpr double kSqrt2 = 1.4142135623730951;
        const double lwz = wheel_center_distance * wz;
        const double inv_r = 1.0 / wheel_radius;

        return {
            ((-vx + vy) / kSqrt2 - lwz) * inv_r,
            ((-vx - vy) / kSqrt2 - lwz) * inv_r,
            ((vx - vy) / kSqrt2 - lwz) * inv_r,
            ((vx + vy) / kSqrt2 - lwz) * inv_r,
        };
    }

    // 正解：输出端轮速 [rad/s] -> 车体系速度 [m/s, rad/s]
    //
    // 从逆解反推（记 u_i = w_i * R）：
    //   u0 = (-vx + vy)/√2 - L*wz
    //   u1 = (-vx - vy)/√2 - L*wz
    //   u2 = ( vx - vy)/√2 - L*wz
    //   u3 = ( vx + vy)/√2 - L*wz
    // 于是：
    //   Σu_i          = -4*L*wz         ->  wz = -(Σu_i) / (4L)
    //   u2+u3-u0-u1   = 2√2 * vx        ->  vx = (u2+u3-u0-u1) / (2√2)
    //   u0+u3-u1-u2   = 2√2 * vy        ->  vy = (u0+u3-u1-u2) / (2√2)
    //
    // ⚠️ 必须乘 wheel_radius：逆解是 v/R，正解要乘回 R。
    //    漏掉它会让观测量差 1/R = 12.5 倍。
    [[nodiscard]] std::array<double, 3> forward(
        const std::array<double, 4>& wheel_vel) const {
        constexpr double kSqrt2 = 1.4142135623730951;
        const double r = wheel_radius;
        const double u0 = wheel_vel[0] * r, u1 = wheel_vel[1] * r;
        const double u2 = wheel_vel[2] * r, u3 = wheel_vel[3] * r;

        return {
            (u2 + u3 - u0 - u1) / (2.0 * kSqrt2),                 // vx
            (u0 + u3 - u1 - u2) / (2.0 * kSqrt2),                 // vy
            -(u0 + u1 + u2 + u3) / (4.0 * wheel_center_distance),  // wz
        };
    }
};

}  // namespace sentry_control