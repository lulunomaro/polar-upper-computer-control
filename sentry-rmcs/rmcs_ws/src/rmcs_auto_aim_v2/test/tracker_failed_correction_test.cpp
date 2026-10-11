#include "kernel/tracker.hpp"
#include "kernel/command_safety.hpp"
#include "module/tracker/model/robot.hpp"
#include "utility/math/solve_pnp/pnp_solution.hpp"

#include <cstdio>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <thread>

using namespace rmcs;
using namespace rmcs::kernel;
using namespace std::chrono_literals;
static_assert(std::same_as<Clock, std::chrono::steady_clock>);

static std::string rune_dump_path;
extern "C" auto __real_fopen(const char*, const char*) -> FILE*;
extern "C" auto __wrap_fopen(const char* path, const char* mode) -> FILE* {
    if (std::string_view { path } == "/tmp/rune_sine_dump.csv") path = rune_dump_path.c_str();
    return __real_fopen(path, mode);
}

int checks = 0;
auto require(bool value, const char* message) -> void {
    ++checks;
    if (!value) throw std::runtime_error { message };
}

int main(int argc, char** argv) {
    try {
        require(argc == 3, "usage: tracker_failed_correction_test config.yaml writable_fixture_directory");
        const auto config = YAML::LoadFile(argv[1]);
        const auto K = config["camera_matrix"].as<std::array<double, 9>>();
        const auto D = config["distort_coeff"].as<std::array<double, 5>>();
        const auto tf = Transform { .translation = Translation { .24, 0., .06 },
            .orientation = Orientation::kIdentity() };
        const auto mode_file = std::string { argv[2] } + "/failed_correction_mode";
        rune_dump_path = std::string { argv[2] } + "/failed_correction_rune.csv";
        { std::ofstream file { mode_file }; file << "multi_ekf\n"; require(bool(file), "isolated mode fixture written"); }
        Tracker tracker { config["tracker"], mode_file };
        tracker.update_camera(K); tracker.update_camera(D); tracker.update_camera(tf);
        tracker.update_image_size(1440, 1080); tracker.update_track_color(CampColor::BLUE);
        tracker.update_track_genre(DeviceIds { DeviceId::INFANTRY_3 }); tracker.update_aim_intent(true);
        auto armor = Armor2d { .genre = DeviceId::INFANTRY_3, .color = ArmorColor::BLUE,
            .shape = ArmorShape::SMALL, .confidence = .99,
            .tl = { 641.6871821f, 858.2669566f }, .tr = { 760.9241061f, 858.2669566f },
            .br = { 760.8812117f, 907.5572070f }, .bl = { 641.7300765f, 907.5572070f },
            .center = { 701.3056441f, 882.9120818f } };
        util::RobustPnpSolution pnp;
        pnp.input.feature.from(K); pnp.input.feature.from(D);
        pnp.input.feature.orientation = tf.orientation; pnp.input.feature.translation = tf.translation;
        pnp.input.armor2d = armor;
        require(pnp.solve(), "training plate has a real valid PnP pose");
        auto pose = pnp.result.armor3d; pose.id = 0;
        const auto feed = [&](const Armor2d& plate, const Armor3d& position) {
            tracker.clean(); tracker.store(std::span<const Armor2d> { &plate, 1 });
            tracker.store(std::span<const Armor3d> { &position, 1 });
            return tracker.execute(Clock::now());
        };
        Trackable::Unique result;
        for (int i = 0; i < 36; ++i) { result = feed(armor, pose); std::this_thread::sleep_for(28ms); }
        require(result && result->get_aimpoints().size() == 4, "training actually converges a whole-robot EKF");
        require(tracker.observed_selected_target(), "training observation is current");
        const auto old_center = result->get_direction();
        const auto old_observation_stamp = result->get_timestamp();

        auto fc = FireController::Config { };
        fc.bullet_speed = 22.5; fc.shoot_delay = .02;
        fc.rune_idle_duration = fc.rune_shoot_duration = .2;
        FireController fire { fc };
        ObservationResultGate gate;
        Trackable::Unique current;
        require(accept_observation_result(gate, current, old_observation_stamp, true, result, Clock::now()),
            "last real observation accepted");
        auto state = FireController::State { .timestamp = Clock::now() };
        auto output = safe_control_tick(fire, current, state, gate.shoot_allowed());
        require(output.should_track, "real fire solver solves trained target");
        state.yaw = output.aimed.aim_yaw; state.pitch = output.aimed.pitch;
        output = safe_control_tick(fire, current, state, gate.shoot_allowed());
        require(output.aimed.shoot, "measured gimbal initially aligned to old real observation");
        const auto empty_stamp = Clock::now();
        Trackable::Unique empty;
        require(accept_observation_result(gate, current, empty_stamp, false, empty, empty_stamp),
            "explicit empty inhibits before failed correction");
        state.timestamp = empty_stamp;
        require(!safe_control_tick(fire, current, state, gate.shoot_allowed()).aimed.shoot,
            "empty result actually inhibits the real fire solver");

        auto shifted = armor;
        shifted.tl.x += 500; shifted.tr.x += 500; shifted.bl.x += 500; shifted.br.x += 500; shifted.center.x += 500;
        pnp.input.armor2d = shifted;
        require(pnp.solve(), "shifted plate has a real valid PnP pose");
        auto shifted_pose = pnp.result.armor3d; shifted_pose.id = 1;
        auto rejected = armor;
        rejected.tl = { 900.f, 100.f }; rejected.tr = { 1300.f, 100.f };
        rejected.bl = { 900.f, 110.f }; rejected.br = { 1300.f, 110.f }; rejected.center = { 1100.f, 105.f };
        pnp.input.armor2d = rejected;
        require(!pnp.solve(), "wider rectangle really fails PnP; no stubbed solver");
        const auto all = std::array { rejected, shifted };
        tracker.clean(); tracker.store(std::span<const Armor2d> { all });
        tracker.store(std::span<const Armor3d> { &shifted_pose, 1 });
        const auto failed_frame_stamp = Clock::now();
        result = tracker.execute(failed_frame_stamp);
        const auto stats = tracker.frame_stats();
        require(stats.accepted2d == 2 && stats.accepted3d == 1, "exact two-2D/one-3D counterexample reached Tracker");
        require(bool(result), "valid current 3D retains a direct fallback");
        require(accept_observation_result(gate, current, failed_frame_stamp,
            tracker.observed_selected_target(), result, Clock::now()), "completed frame result accepted");
        // Crucially keep measured gimbal at the OLD aligned angles.
        state.timestamp = Clock::now();
        output = safe_control_tick(fire, current, state, gate.shoot_allowed());
        const auto point = result->get_direction();
        std::cout << "counterexample plates=" << result->get_aimpoints().size()
                  << " observed=" << tracker.observed_selected_target()
                  << " center_move=" << std::hypot(point.x-old_center.x,point.y-old_center.y,point.z-old_center.z)
                  << " old_gimbal_yaw=" << state.yaw
                  << " current_pose_yaw=" << std::atan2(shifted_pose.translation.y,shifted_pose.translation.x)
                  << " shoot_at_old_angles=" << output.aimed.shoot << '\n';
        require(result->get_aimpoints().size() == 1,
            "failed correction/init must not restamp a retained four-plate model");
        require(tracker.observed_selected_target() && result->get_timestamp() == failed_frame_stamp,
            "legal current 3D fallback still reports an exact current observation");
        require(std::hypot(point.x-shifted_pose.translation.x, point.y-shifted_pose.translation.y,
            point.z-shifted_pose.translation.z) < 1e-9, "fallback is the actual current pose, not old center");
        require(output.should_track && !output.aimed.shoot, "real fire solver inhibits at old measured angles");
        state.yaw = output.aimed.aim_yaw; state.pitch = output.aimed.pitch;
        require(safe_control_tick(fire, current, state, gate.shoot_allowed()).aimed.shoot,
            "legitimate new alignment can shoot the valid current fallback");

#ifndef RMCS_LEGACY_CORRECTION_BASELINE
        // Compile this regression against the old void API only for before/after
        // reproduction. Normal CMake builds always check the new result contract.
        auto rc = RobotModel::Config { };
        rc.noise_rotation_angle = config["tracker"]["robot"]["noise_rotation_angle"].as<double>();
        rc.noise_rotation_speed = config["tracker"]["robot"]["noise_rotation_speed"].as<double>();
        RobotModel model { rc };
        model.update_camera(K, D); model.update_transform(tf);
        require(model.init(std::span<const Armor2d> { &armor, 1 }), "API test model initialized");
        for (int i = 0; i < 36; ++i) {
            model.predict(.028);
            require(model.correct(std::span<const Armor2d> { &armor, 1 }, {}), "accepted EKF correction returns true");
        }
        model.predict(.028);
        require(!model.correct(std::span<const Armor2d> { all }, {}), "all updates rejected plus init failure returns false");
        require(!model.correct({}, {}), "no anchor and unsuccessful empty init returns false");
        require(model.correct(std::span<const Armor2d> { &shifted, 1 }, {}), "successful rebuild from actual current plate returns true");
        require(!model.converge(), "successful rebuild is a new unconverged model, not retained confidence");
#endif
        shifted_pose.id = 0;
        for (int i = 0; i < 36; ++i) { result = feed(shifted, shifted_pose); std::this_thread::sleep_for(28ms); }
        require(result && result->get_aimpoints().size() == 4 && tracker.observed_selected_target(),
            "genuine single-plate observations reconverge after failed model removal");
        std::cout << "PASS: " << checks << " failed-correction status/direct fallback/real fire/reacquisition checks\n";
    } catch (const std::exception& e) { std::cerr << "FAIL: " << e.what() << '\n'; return 1; }
}
