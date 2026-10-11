#include "kernel/command_safety.hpp"

#include <cstdlib>
#include <iostream>
#include <string>

using namespace rmcs;
using namespace rmcs::kernel;
using namespace std::chrono_literals;

static_assert(std::same_as<Clock, std::chrono::steady_clock>,
    "Safety tests must compile against the production steady clock");

namespace {

int checks = 0;

auto require(bool condition, const char* description) -> void {
    ++checks;
    if (!condition) {
        std::cerr << "FAIL: " << description << '\n';
        std::exit(1);
    }
}

struct StaticTarget {
    Point3d point { 5.0, 0.0, 0.0 };
    Vector3d velocity { 0.1, 0.2, 0.3 };
    Vector3d acceleration { 0.4, 0.5, 0.6 };

    auto get_direction() const -> Point3d { return point; }
    auto get_rotation_speed() const -> double { return 0.0; }
    auto get_aimpoints() const -> AimPoints {
        auto p = AimPoint { point };
        p.ff_v = velocity;
        p.ff_a = acceleration;
        return { p };
    }
    auto transition(double) -> void { }
};

auto configuration() -> FireController::Config {
    auto config = FireController::Config { };
    config.bullet_speed = 22.5;
    config.shoot_delay = 0.02;
    config.rune_idle_duration = 0.2;
    config.rune_shoot_duration = 0.2;
    return config;
}

auto target_at(Timestamp stamp, Point3d point = Point3d { 5.0, 0.0, 0.0 }) -> Trackable::Unique {
    return make_trackable(stamp, StaticTarget { .point = point }, DeviceId::HERO);
}

auto expect_safe(const SafeControlOutput& output) -> void {
    require(!output.should_track, "unsafe tracking output cleared");
    require(!output.aimed.shoot, "unsafe firing output cleared");
    require(!output.aimed.pre_aim, "old pre-aim status cleared");
    require(std::isnan(output.aimed.aim_yaw) && std::isnan(output.aimed.pitch),
        "old aim angles invalidated");
    require(std::isnan(output.aimed.target.x) && std::isnan(output.aimed.target.y)
        && std::isnan(output.aimed.target.z), "old control direction invalidated");
    require(std::isnan(output.aimed.center.x) && std::isnan(output.aimed.center.y)
        && std::isnan(output.aimed.center.z), "old center invalidated");
    require(std::isnan(output.aimed.attack.x) && std::isnan(output.aimed.attack.y)
        && std::isnan(output.aimed.attack.z), "old attack point invalidated");
    require(output.aimed.target.ff_v.norm() == 0.0, "velocity feedforward cleared");
    require(output.aimed.target.ff_a.norm() == 0.0, "acceleration feedforward cleared");
}

} // namespace

int main() {
    const auto t0 = Timestamp { 1000s };
    FireController fire { configuration() };
    auto state = FireController::State { .timestamp = t0 };
    auto target = target_at(t0);

    auto output = safe_control_tick(fire, target, state);
    require(output.should_track, "real fire controller solves normal target");
    state.yaw = output.aimed.aim_yaw;
    state.pitch = output.aimed.pitch;
    output = safe_control_tick(fire, target, state);
    require(output.aimed.shoot, "aligned real fire solution authorizes shot");
    require(output.aimed.target.ff_v.norm() > 0.0 && output.aimed.target.ff_a.norm() > 0.0,
        "valid solution retains real nonzero feedforward");
    const auto good = output;

    // A new observation that cannot be solved must replace the preceding shot.
    state.timestamp = t0 + 10ms;
    target = target_at(state.timestamp, Point3d { 0.0, 0.0, 0.0 });
    fire.update(state);
    require(!fire.aim(*target), "fixture exercises actual trajectory nullopt");
    output = safe_control_tick(fire, target, state);
    expect_safe(output);
    require(bool(target), "solve failure does not erase a fresh track");
    for (int i = 1; i <= 200; ++i) {
        state.timestamp = t0 + i * 10ms;
        target = target_at(state.timestamp, Point3d { 0.0, 0.0, 0.0 });
        output = safe_control_tick(fire, target, state);
        expect_safe(output);
    }

    // No new camera frame keeps the original 100 ms coast, without restamping.
    target = target_at(t0);
    for (auto age : { 0ms, 10ms, 99ms, 100ms }) {
        state.timestamp = t0 + age;
        output = safe_control_tick(fire, target, state);
        require(output.should_track, "original inclusive coast interval retained");
        require(target->get_timestamp() == t0, "coast never renews observation timestamp");
    }
    state.timestamp = t0 + 100ms + 1ns;
    output = safe_control_tick(fire, target, state);
    expect_safe(output);
    require(!target, "expired observation cleared");
    expect_safe(safe_control_tick(fire, target, state));

    state.timestamp = t0;
    target = target_at(Timestamp { });
    expect_safe(safe_control_tick(fire, target, state));
    require(!target, "zero timestamp rejected");
    target = target_at(Timestamp::min());
    expect_safe(safe_control_tick(fire, target, state));
    require(!target, "negative extreme timestamp rejected without subtraction overflow");
    target = target_at(t0 + 1ns);
    expect_safe(safe_control_tick(fire, target, state));
    require(!target, "future timestamp rejected even by one nanosecond");
    target = target_at(t0 - 101ms);
    expect_safe(safe_control_tick(fire, target, state));
    require(!target, "old incoming command rejected");

    target = target_at(t0);
    output = safe_control_tick(fire, target, state, false);
    require(output.should_track && !output.aimed.shoot, "manual release inhibits shot immediately");
    state.yaw = kNaN;
    expect_safe(safe_control_tick(fire, target, state));
    state.yaw = good.aimed.aim_yaw;
    state.pitch = kNaN;
    expect_safe(safe_control_tick(fire, target, state));
    state.pitch = good.aimed.pitch;

    require(finite_control_solution(good.aimed), "finite real solution passes output gate");
    for (int field = 0; field != 8; ++field) {
        auto bad = good.aimed;
        switch (field) {
        case 0: bad.aim_yaw = kNaN; break;
        case 1: bad.pitch = kNaN; break;
        case 2: bad.target.x = kNaN; break;
        case 3: bad.center.y = kNaN; break;
        case 4: bad.attack.z = kNaN; break;
        case 5: bad.target.ff_v.x = kNaN; break;
        case 6: bad.target.ff_a.y = kNaN; break;
        case 7: bad.target.ff_a.z = std::numeric_limits<double>::infinity(); break;
        }
        require(!finite_control_solution(bad), "nonfinite solution field rejected");
    }

    // Missing-observation behavior is deliberately separated from the fix.
    auto missing = Trackable::Unique { };
    accept_tracking_command(target, missing);
    require(bool(target), "default missing-observation policy preserves bounded coast");
    accept_tracking_command(target, missing, MissingObservationPolicy::Revoke);
    require(!target, "separate immediate-revoke variant clears target");
    expect_safe(safe_control_tick(fire, target, state));
    auto replacement = target_at(t0);
    accept_tracking_command(target, replacement);
    require(target && target.get() != replacement.get(), "fresh command cloned safely");
    output = safe_control_tick(fire, target, state);
    require(output.should_track && output.aimed.shoot, "tracking and shooting recover after fresh solve");

    std::cout << "PASS: " << checks << " checks; actual FireController, trajectory solver, "
                 "ShootEvaluator and shared production safety helper\n";
}
