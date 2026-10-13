#include "module/tracker/model/robot.hpp"
#include "utility/math/robot.hpp"
#include "utility/math/reprojection.hpp"
#include "utility/math/conversion.hpp"
#include "utility/clock.hpp"
#include <yaml-cpp/yaml.h>
#include <eigen3/Eigen/Geometry>
#include <iostream>
#include <stdexcept>

using namespace rmcs;
namespace {
int checks = 0;
auto check(bool ok, const char* what) -> void {
    ++checks; if (!ok) throw std::runtime_error(what);
}
auto state_values(const RobotModel::State& s) -> std::array<double, 11> {
    return { s.x, s.y, s.z, s.vx, s.vy, s.vz, s.rotation_angle, s.rotation_speed,
        s.radius_forward, s.radius_lateral, s.height_lateral };
}
}
int main(int argc, char** argv) {
    try {
        check(argc == 2, "recorded observation fixture path required");
        const auto fixture = YAML::LoadFile(argv[1]);
        const auto K = fixture["camera_matrix"].as<std::array<double, 9>>();
        const auto D = fixture["distortion"].as<std::array<double, 5>>();
        RobotModel::Config config {};
        config.noise_x = fixture["robot_config"]["noise_x"].as<double>();
        config.noise_y = fixture["robot_config"]["noise_y"].as<double>();
        config.noise_z = fixture["robot_config"]["noise_z"].as<double>();
        config.noise_vx = fixture["robot_config"]["noise_vx"].as<double>();
        config.noise_vy = fixture["robot_config"]["noise_vy"].as<double>();
        config.noise_vz = fixture["robot_config"]["noise_vz"].as<double>();
        config.noise_rotation_angle = fixture["robot_config"]["noise_rotation_angle"].as<double>();
        config.noise_rotation_speed = fixture["robot_config"]["noise_rotation_speed"].as<double>();
        config.noise_observation = fixture["robot_config"]["noise_observation"].as<double>();
        std::unique_ptr<RobotModel> a, b;
        Timestamp last {};
        util::CameraFeature camera; camera.from(K); camera.from(D);
        std::vector<Armor2d> observations, last_observations;
        bool saw_bad = false, saw_recovery = false;
        for (const auto& frame : fixture["frames"]) {
            const auto control_ns = frame["control_ns"].as<long long>();
            const auto exposure_ns = frame["exposure_ns"].as<long long>();
            Clock::injected = Timestamp { std::chrono::nanoseconds { control_ns } };
            const auto exposure = Timestamp { std::chrono::nanoseconds { exposure_ns } };
            const auto qa = frame["own_q"].as<std::array<double, 4>>();
            const Eigen::Quaterniond q { qa[0], qa[1], qa[2], qa[3] };
            camera.orientation = Orientation { q };
            camera.translation = Translation { q * Eigen::Vector3d { .24, 0, .06 } };
            observations.clear();
            for (const auto& raw : frame["armors2d"]) {
                if (raw["color"].as<int>() != static_cast<int>(ArmorColor::BLUE)) continue;
                Armor2d armor {};
                armor.genre = static_cast<DeviceId>(raw["id"].as<int>());
                armor.color = ArmorColor::BLUE; armor.shape = static_cast<ArmorShape>(raw["shape"].as<int>());
                armor.confidence = raw["confidence"].as<float>();
                std::array<cv::Point2f*, 4> corners { &armor.tl, &armor.tr, &armor.br, &armor.bl };
                for (int index = 0; index < 4; ++index) {
                    corners[index]->x = raw["corners"][index][0].as<float>();
                    corners[index]->y = raw["corners"][index][1].as<float>();
                }
                armor.center = .25f * (armor.tl + armor.tr + armor.br + armor.bl);
                observations.push_back(armor);
            }
            if (observations.empty()) continue;
            last_observations = observations;
            for (auto* slot : { &a, &b }) {
                if (!*slot) {
                    *slot = std::make_unique<RobotModel>(config);
                    (*slot)->update_camera(K, D);
                    (*slot)->update_transform({ camera.translation, camera.orientation });
                    check((*slot)->init(observations), "actual accepted detector seed initializes");
                } else {
                    (*slot)->update_transform({ camera.translation, camera.orientation });
                    (*slot)->predict(std::chrono::duration<double>(exposure - last).count());
                    if (!(*slot)->correct(observations, {})) slot->reset();
                }
            }
            last = exposure;
            if (exposure_ns == 412500000) {
                check(a && b, "bad-association fixture keeps model available for further correction");
                check(a->state().rotation_speed < -10, "recorded wrong-direction model actually reproduced");
                check(!a->converge() && !b->converge(), "bad posterior cannot become output-ready on its tenth correction");
                saw_bad = true;
            }
            if (exposure_ns == 887500000) {
                check(a && b && a->converge() && b->converge(), "clean subsequent observations recover model output readiness");
                check(a->state().rotation_speed > 10, "recovered sequence has positive learned rotation");
                saw_recovery = true;
            }
        }
        check(saw_bad && saw_recovery, "both required source-layer counterexample events executed");
        observations = last_observations;
        check(a && b && !observations.empty(), "final accepted observation exists");
        Clock::injected += std::chrono::milliseconds { 10 };
        a->predict(.01); b->predict(.01);
        Lightbar2d stray {}; stray.upper = Point2d { 1e6, 1e6 }; stray.lower = Point2d { 1e6, 1e6 + 1 };
        check(a->correct(observations, {}), "clean correction accepted");
        check(b->correct(observations, std::span<const Lightbar2d> { &stray, 1 }), "mixed correction accepted despite rejected extra bar");
        check(state_values(a->state()) == state_values(b->state()), "rejected extra bar changes no state value");
        check(a->converge() && b->converge(), "rejected extra bar does not poison readiness of good accepted bars");
        check(!a->correct({}, {}), "empty correction remains a failed observation");
        check(!a->converge(), "failed correction cannot retain an old consistency flag");
        check(a->init(observations) && !a->converge(), "successful reinitialization clears readiness until convergence");
        std::cout << "PASS checks=" << checks << '\n';
    } catch (const std::exception& e) { std::cerr << "FAIL: " << e.what() << '\n'; return 1; }
}
