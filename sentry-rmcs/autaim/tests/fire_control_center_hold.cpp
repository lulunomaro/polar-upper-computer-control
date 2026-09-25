#include "kernel/fire_control.hpp"
#include "utility/clock.hpp"

#include <cmath>
#include <iostream>
#include <vector>

using namespace rmcs;
using namespace rmcs::kernel;

struct FourArmorState {
    auto get_aimpoints() const -> std::vector<Point3d> {
        // Every plate lies outside the configured 20-degree attack window.
        return {
            Point3d { 2.8, +0.2, 0.1 }, Point3d { 2.8, -0.2, 0.1 },
            Point3d { 3.2, +0.2, 0.1 }, Point3d { 3.2, -0.2, 0.1 },
        };
    }
    auto get_direction() const -> Point3d { return Point3d { 3.0, 0.0, 0.1 }; }
    auto get_rotation_speed() const -> double { return 0.0; }
    auto transition(double) -> void { }
};

auto main() -> int {
    auto config = FireController::Config { };
    config.bullet_speed = 22.5;
    config.shoot_delay = 0.0;
    config.attack_window = 20.0;
    config.rune_idle_duration = 0.4;
    config.rune_shoot_duration = 0.2;

    const auto now = Clock::now();
    const auto target = make_trackable(now, FourArmorState { }, DeviceId::INFANTRY_3);
    auto state = FireController::State { };
    state.timestamp = now;

    config.attack_preaim = false;
    auto center_hold = FireController { config };
    center_hold.update(state);
    const auto hold = center_hold.aim(*target);
    if (!hold || !hold->pre_aim || hold->shoot
        || std::abs(hold->attack.x - 3.0) > 1e-6
        || std::abs(hold->attack.y) > 1e-6) {
        std::cerr << "disabled pre-aim did not hold center and suppress shooting\n";
        return 1;
    }

    config.attack_preaim = true;
    auto boundary_aim = FireController { config };
    boundary_aim.update(state);
    const auto boundary = boundary_aim.aim(*target);
    if (!boundary || !boundary->pre_aim || std::abs(boundary->attack.y) < 1e-3) {
        std::cerr << "enabled pre-aim did not retain boundary behavior\n";
        return 1;
    }

    std::cout << "center hold and boundary pre-aim behavior verified\n";
    return 0;
}
