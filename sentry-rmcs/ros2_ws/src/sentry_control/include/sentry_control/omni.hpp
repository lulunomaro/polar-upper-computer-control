#pragma once

#include <array>
#include <cmath>

namespace sentry_control {

// -----------------------------------------------------------------------------
// 四轮全向底盘运动学
//
// ⚠️ 轮序/符号以**实车哨兵固件**为准，不要照抄同名的另一份文件：
//
//   ✅ 正确来源：实车哨兵 RMUL26 分支
//        rmul26_sentineil/application/chassis/chassis_omni.c 的 ChassisConsole()
//        （本工作区副本：StandardRobotpp-sentry/application/chassis/chassis_omni.c:278-281）
//           轮0(ID1) = ((-vx - vy)/√2 - L*wz) / R
//           轮1(ID2) = (( vx - vy)/√2 - L*wz) / R
//           轮2(ID3) = (( vx + vy)/√2 - L*wz) / R
//           轮3(ID4) = ((-vx + vy)/√2 - L*wz) / R
//        实车把 4 个电流值按 (w0,w1,w2,w3) 依次发到 0x200 的第 1..4 槽，
//        即"轮 i ↔ 电机 ID i+1"，所以上面的下角标就是电机 ID。
//
//   ❌ 错误来源：StandardRobotpp/application/chassis/chassis_omni.c:324-327
//        那份是**另一台车的轮序**（整体循环移一位 + 全反号）：
//           轮0 = ((-vx + vy)/√2 - L*wz) / R
//        抄成这份会让底盘**整体转 90°**：命令 +vx（前进）实际走出 vy 的方向，
//        而且因为是整体循环置换，任何单轮取反都救不回来。
//        实车在 2026-04-13 的 "🎉 init: 仓库建立&哨兵代码提交"（commit 4b30871）
//        里同时改了「逆解公式」和「发送顺序」，两处合起来 = 4 轮全部反号，
//        说明那次是刻意按**新车电机安装方向**重标的；抄旧文件就会退回去。
//
//   ⚠️ 台架复核（10 秒）：把车架空，SC 上档，网上发
//        /sentry/command {vx: +0.3, vy: 0, wz: 0, take_over: true}
//      4 个轮子都应该朝"让车前进"的方向转；再发 vy=+0.3 应该是横移。
//      若两者互换 → 轮序错（回到 90° 旋转的 bug）。
//
// 这里用**输出端**口径（不含减速比），原因是 sentry_bridge 的 DjiMotor 已把
// 反馈统一折算到输出端 SI 单位（angle[rad] / velocity[rad/s] / torque[N·m]），
// 控制器必须与它同口径，否则就是当初那个"差 14 倍"的 bug。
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
            ((-vx - vy) / kSqrt2 - lwz) * inv_r,
            ((vx - vy) / kSqrt2 - lwz) * inv_r,
            ((vx + vy) / kSqrt2 - lwz) * inv_r,
            ((-vx + vy) / kSqrt2 - lwz) * inv_r,
        };
    }

    // 正解：输出端轮速 [rad/s] -> 车体系速度 [m/s, rad/s]
    //
    // 从逆解反推（记 u_i = w_i * R）：
    //   u0 = (-vx - vy)/√2 - L*wz
    //   u1 = ( vx - vy)/√2 - L*wz
    //   u2 = ( vx + vy)/√2 - L*wz
    //   u3 = (-vx + vy)/√2 - L*wz
    // 于是：
    //   Σu_i          = -4*L*wz         ->  wz = -(Σu_i) / (4L)
    //   u2+u3-u0-u1   = 2√2 * vy        ->  vy = (u2+u3-u0-u1) / (2√2)
    //   u0+u3-u1-u2   = -2√2 * vx       ->  vx = -(u0+u3-u1-u2) / (2√2)
    //
    // ⚠️ 必须乘 wheel_radius：逆解是 v/R，正解要乘回 R。
    //    漏掉它会让观测量差 1/R = 12.5 倍。
    // ⚠️ vx 那一项带负号：轮序换过以后 u0+u3-u1-u2 的符号也跟着变，
    //    照抄旧写法的正号会让 /sentry/chassis/state 的 vx 反号。
    [[nodiscard]] std::array<double, 3> forward(
        const std::array<double, 4>& wheel_vel) const {
        constexpr double kSqrt2 = 1.4142135623730951;
        const double r = wheel_radius;
        const double u0 = wheel_vel[0] * r, u1 = wheel_vel[1] * r;
        const double u2 = wheel_vel[2] * r, u3 = wheel_vel[3] * r;

        return {
            -(u0 + u3 - u1 - u2) / (2.0 * kSqrt2),                 // vx
            (u2 + u3 - u0 - u1) / (2.0 * kSqrt2),                  // vy
            -(u0 + u1 + u2 + u3) / (4.0 * wheel_center_distance),  // wz
        };
    }
};

}  // namespace sentry_control
