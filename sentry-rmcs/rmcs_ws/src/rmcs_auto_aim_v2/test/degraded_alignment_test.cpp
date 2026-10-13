#include "kernel/fire_control.hpp"
#include "module/fire_control/trajectory_solution.hpp"

#include <cstdlib>
#include <iostream>
#include <numbers>
#include <string_view>

using namespace rmcs;
using namespace rmcs::kernel;
using namespace std::chrono_literals;

static_assert(std::same_as<Clock, std::chrono::steady_clock>,
    "Alignment tests must compile against the production steady clock");

namespace {

struct SpinningTarget {
    double phase = 0.0;
    double omega = 20.0;

    auto get_direction() const -> Point3d { return Point3d { 5.0, 0.0, 0.0 }; }
    auto get_rotation_speed() const -> double { return omega; }
    auto transition(double seconds) -> void { phase += omega * seconds; }
    auto get_aimpoints() const -> AimPoints {
        auto points = AimPoints { };
        for (int i = 0; i < 4; ++i) {
            const double theta = phase + i * std::numbers::pi / 2.0;
            points.emplace_back(5.0 + 0.25 * std::cos(theta), 0.25 * std::sin(theta), 0.0);
        }
        return points;
    }
};

auto require(bool condition, const char* message) -> void {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        std::exit(1);
    }
}

} // namespace

int main(int argc, char** argv) {
    require(argc == 2, "pass --expect-unsafe or --expect-safe");
    const auto expected = std::string_view { argv[1] };
    require(expected == "--expect-safe" || expected == "--expect-unsafe", "unknown expectation");
    const bool expect_safe = expected == "--expect-safe";
    auto config = FireController::Config { };
    config.bullet_speed = 22.5;
    config.shoot_delay = 0.02;
    config.rune_idle_duration = 0.2;
    config.rune_shoot_duration = 0.2;
    FireController fire { config };

    // Arrange the physical four-armor rotation so its front armor crosses the
    // center ray at the actual trajectory solver's time of impact.
    auto trajectory = TrajectorySolution { };
    trajectory.input.v0 = config.bullet_speed;
    trajectory.input.point = Point3d { 5.0, 0.0, 0.0 };
    const auto solution = trajectory.solve();
    require(bool(solution), "real center trajectory must solve");
    const double phase = std::numbers::pi - 20.0 * (solution->fly_time + config.shoot_delay);
    const auto t0 = Timestamp { 1000s };
    auto target = make_trackable(t0, SpinningTarget { .phase = phase }, DeviceId::HERO);

    auto probe = [&](double yaw, double pitch) {
        fire.update({ .timestamp = t0, .yaw = yaw, .pitch = pitch });
        const auto result = fire.aim(*target);
        require(bool(result), "real degraded controller should retain center tracking");
        require(!result->pre_aim, "fixture must enter degraded branch, not pre-aim");
        require(std::abs(result->attack.x - 5.0) < 1e-10
            && std::abs(result->attack.y) < 1e-10, "degraded solution aims at center");
        return result->shoot;
    };

    const bool yaw_error = probe(solution->yaw + 1.0, solution->pitch);
    const bool pitch_error = probe(solution->yaw, solution->pitch + 0.5);
    const bool both_errors = probe(solution->yaw + 1.0, solution->pitch + 0.5);
    const bool aligned = probe(solution->yaw, solution->pitch);
    std::cout << "omega=20 rad/s, threshold=" << config.degraded_angle_speed
              << "; yaw_error_shoot=" << yaw_error << "; pitch_error_shoot=" << pitch_error
              << "; both_errors_shoot=" << both_errors << "; aligned_shoot=" << aligned << '\n';
    require(yaw_error == !expect_safe && pitch_error == !expect_safe && both_errors == !expect_safe,
        "degraded actual-gimbal alignment behavior differs from expectation");
    require(aligned, "aligned front armor on ray must remain shootable");

    target = make_trackable(t0,
        SpinningTarget { .phase = phase + std::numbers::pi / 4.0 }, DeviceId::HERO);
    require(!probe(solution->yaw, solution->pitch), "aligned gimbal without armor on ray must not fire");
    std::cout << "PASS: " << (expect_safe ? "fixed alignment gate" : "original unsafe counterexample")
              << "; real FireController, ballistic solver and rotating four-armor fixture\n";
}
