#include "kernel/tracker.hpp"
#include "kernel/observation_events.hpp"
#include "module/tracker/model/virtual_rune.hpp"
#include "utility/math/solve_pnp/pnp_solution.hpp"

#include <cstdio>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string_view>

using namespace rmcs;
using namespace rmcs::kernel;
using namespace std::chrono_literals;
static_assert(std::same_as<Clock, std::chrono::steady_clock>);

// Test-only link wrapper confines an existing RuneModel diagnostic file to the
// requested fixture directory. Production model source is not changed.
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
        require(argc == 3, "usage: tracker_observation_test config.yaml writable_fixture_directory");
        const auto config = YAML::LoadFile(argv[1]);
        const auto mode_file = std::string { argv[2] } + "/tracking_mode";
        rune_dump_path = std::string { argv[2] } + "/rune_sine_dump.csv";
        const auto set_mode = [&](const char* mode) {
            std::ofstream file { mode_file };
            file << mode << '\n';
            require(bool(file), "isolated mode fixture written");
        };
        const auto K = config["camera_matrix"].as<std::array<double, 9>>();
        const auto D = config["distort_coeff"].as<std::array<double, 5>>();
        const auto tf = Transform { .translation = Translation { .24, 0., .06 },
            .orientation = Orientation::kIdentity() };
        const auto configure = [&](Tracker& tracker, DeviceId id) {
            tracker.update_camera(K); tracker.update_camera(D); tracker.update_camera(tf);
            tracker.update_image_size(1440, 1080); tracker.update_track_color(CampColor::BLUE);
            tracker.update_track_genre(DeviceIds { id }); tracker.update_aim_intent(true);
        };
        const auto t = Clock::now();
        auto armor = Armor2d { .genre = DeviceId::INFANTRY_3, .color = ArmorColor::BLUE,
            .shape = ArmorShape::SMALL, .confidence = .99,
            .tl = { 641.6871821f, 858.2669566f }, .tr = { 760.9241061f, 858.2669566f },
            .br = { 760.8812117f, 907.5572070f }, .bl = { 641.7300765f, 907.5572070f },
            .center = { 701.3056441f, 882.9120818f } };
        util::RobustPnpSolution pnp;
        pnp.input.feature.from(K); pnp.input.feature.from(D);
        pnp.input.feature.orientation = tf.orientation;
        pnp.input.feature.translation = tf.translation;
        pnp.input.armor2d = armor;
        require(pnp.solve(), "real PnP fixture solves");
        auto pose = pnp.result.armor3d; pose.id = 0;
        set_mode("single");
        Tracker single { config["tracker"], mode_file };
        configure(single, DeviceId::INFANTRY_3);
        single.store(std::span<const Armor2d> { &armor, 1 });
        single.store(std::span<const Armor3d> { &pose, 1 });
        auto result = single.execute(t);
        require(bool(result) && single.observed_selected_target(), "direct armor reports current observation");
        single.clean(); result = single.execute(t + 10ms);
        require(!result && !single.observed_selected_target(), "empty direct frame clears current-observation flag");

        set_mode("multi_ekf");
        Tracker outpost { config["tracker"], mode_file };
        configure(outpost, DeviceId::OUTPOST);
        armor.genre = pose.genre = DeviceId::OUTPOST;
        for (int i = 0; i < 150; ++i) {
            outpost.clean();
            outpost.store(std::span<const Armor2d> { &armor, 1 });
            outpost.store(std::span<const Armor3d> { &pose, 1 });
            result = outpost.execute(t + i * 10ms);
        }
        require(result && result->get_aimpoints().size() == 3, "real outpost model converged (no direct fallback)");
        require(outpost.observed_selected_target(), "corrected outpost reports current observation");
        outpost.clean(); result = outpost.execute(t + 1500ms);
        require(bool(result), "outpost fixture actually returns retained model");
        require(!outpost.observed_selected_target(), "retained outpost is explicitly not a new observation");

        Tracker rune { config["tracker"], mode_file };
        configure(rune, DeviceId::RUNE);
        auto vc = VirtualRuneModel::Config { };
        vc.x = 6.; vc.y = 0.; vc.z = .5;
        VirtualRuneModel fixture { vc };
        fixture.update_camera(K); fixture.update_camera(D); fixture.update_transform(tf);
        fixture.update(t);
        require(!fixture.icons().empty() && !fixture.bullseyes().empty(), "virtual rune geometric fixture has observations");
        rune.store(fixture.icons()); rune.store(fixture.bullseyes());
        result = rune.execute(t);
        require(result && result->id() == DeviceId::RUNE, "real rune initializes");
        require(rune.observed_selected_target(), "initialized rune reports current observation");
        rune.clean(); result = rune.execute(t + 10ms);
        require(bool(result) && !rune.observed_selected_target(), "empty rune frame retains model but reports no observation");
        fixture.update(t + 20ms);
        rune.clean(); rune.store(fixture.icons()); result = rune.execute(t + 20ms);
        require(result && result->get_timestamp() == t + 20ms, "icon-only rune fixture advances prediction timestamp");
        require(!rune.observed_selected_target(), "prediction/current timestamp cannot impersonate inactive-blade correction");
        fixture.update(t + 30ms);
        rune.clean(); rune.store(fixture.icons()); rune.store(fixture.bullseyes());
        result = rune.execute(t + 30ms);
        require(result && rune.observed_selected_target(), "new usable rune correction restores current observation");
        std::cout << "PASS: " << checks << " real Tracker/PnP/outpost/rune observation checks; production steady_clock\n";
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n'; return 1;
    }
}
