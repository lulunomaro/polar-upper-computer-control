// No renderer, detector, or hidden target state. Project known 3D geometry as
// public 2D observations to exercise the production EKF with a deterministic clock.
#include "module/tracker/model/robot.hpp"
#include "utility/math/robot.hpp"
#include "utility/math/camera.hpp"
#include "utility/math/conversion.hpp"
#include "utility/math/reprojection.hpp"
#include "utility/clock.hpp"
#include <eigen3/Eigen/Geometry>
#include <iostream>
#include <stdexcept>

using namespace rmcs;
namespace {
int checks = 0;
auto check(bool ok, const char* what) -> void {
    ++checks;
    if (!ok) throw std::runtime_error(what);
}
}
int main() {
    try {
        const std::array<double, 9> K { 1722.231837421459, 0, 701.3056440882832,
            0, 1724.876404292754, 564.5821718351237, 0, 0, 1 };
        const std::array<double, 5> D { -.064232403853946, -.087667493884102, 0, 0, .792381808294582 };
        for (bool rotated_camera : { false, true }) {
            util::CameraFeature camera;
            camera.from(K); camera.from(D);
            const Eigen::Quaterniond q = rotated_camera
                ? Eigen::Quaterniond { Eigen::AngleAxisd { .15, Eigen::Vector3d::UnitZ() }
                    * Eigen::AngleAxisd { .12, Eigen::Vector3d::UnitY() }
                    * Eigen::AngleAxisd { .03, Eigen::Vector3d::UnitX() } }
                : Eigen::Quaterniond::Identity();
            camera.orientation = Orientation { q };
            camera.translation = Translation { q * Eigen::Vector3d { .24, 0, .06 } };
            for (double speed : { 0.0, 4 * std::numbers::pi, -4 * std::numbers::pi }) {
                RobotModel model { RobotModel::Config {} };
                model.update_camera(K, D);
                model.update_transform({ camera.translation, camera.orientation });
                int one_plate = 0, two_plate = 0;
                double max_speed_error = 0.0;
                for (int frame = 0; frame <= 360; ++frame) {
                    const double t = frame / 36.0;
                    Clock::injected = Timestamp { std::chrono::nanoseconds {
                        1000000000 + static_cast<long long>(t * 1e9) } };
                    RobotSolution scene;
                    scene.input.center = Translation { 2.5, 0, -.35 };
                    scene.input.toward = Orientation { Eigen::Quaterniond {
                        Eigen::AngleAxisd { speed * t, Eigen::Vector3d::UnitZ() } } };
                    scene.input.radius_forward = .23; scene.input.radius_lateral = .23;
                    scene.input.height_lateral = 0;
                    scene.input.genre = DeviceId::INFANTRY_3;
                    scene.input.color = ArmorColor::BLUE;
                    const auto armors = scene.solve_armors();
                    const auto bars = scene.solve_lightbars();
                    std::vector<Armor2d> observations;
                    const auto project = [&](Point3d point) {
                        const Eigen::Vector3d local = q.conjugate()
                            * (point.make<Eigen::Vector3d>() - camera.translation.make<Eigen::Vector3d>());
                        return *util::reproject_point(Point3d { util::ros2opencv_position(local) }, camera);
                    };
                    for (int index = 0; index < 4; ++index) {
                        const Eigen::Vector3d front = -(armors[index].orientation.make<Eigen::Quaterniond>()
                            * Eigen::Vector3d::UnitX());
                        const Eigen::Vector3d to_camera = (camera.translation.make<Eigen::Vector3d>()
                            - armors[index].translation.make<Eigen::Vector3d>()).normalized();
                        if (front.dot(to_camera) < std::cos(70 * std::numbers::pi / 180.0)) continue;
                        Armor2d armor {};
                        armor.genre = DeviceId::INFANTRY_3; armor.color = ArmorColor::BLUE;
                        armor.shape = ArmorShape::SMALL; armor.confidence = .99;
                        armor.tl = project(bars[index * 2].upper).make<cv::Point2f>();
                        armor.bl = project(bars[index * 2].lower).make<cv::Point2f>();
                        armor.tr = project(bars[index * 2 + 1].upper).make<cv::Point2f>();
                        armor.br = project(bars[index * 2 + 1].lower).make<cv::Point2f>();
                        armor.center = .25f * (armor.tl + armor.tr + armor.br + armor.bl);
                        observations.push_back(armor);
                    }
                    one_plate += observations.size() == 1;
                    two_plate += observations.size() == 2;
                    if (frame == 0) check(model.init(observations), "known projection initializes");
                    else {
                        model.predict(1.0 / 36.0);
                        check(model.correct(observations, {}), "one/two-plate correction accepted");
                    }
                    check(!model.diverged(), "projected sequence never diverges");
                    const auto state = model.state();
                    check(std::isfinite(state.rotation_speed) && std::isfinite(state.x)
                        && std::isfinite(state.y) && std::isfinite(state.z), "finite model output");
                    if (frame >= 180) {
                        check(model.converge(), "known geometry converges");
                        max_speed_error = std::max(max_speed_error, std::abs(state.rotation_speed - speed));
                        check(std::abs(state.rotation_speed - speed) < .1, "signed rotation estimate stays within 0.1 rad/s");
                        if (speed != 0.0) check(std::abs(state.x - 2.5) < .01, "rotating center stays within 1 cm");
                    }
                }
                check(one_plate > 0 && (speed == 0.0 || two_plate > 0), "visibility transition exercised");
                std::cout << "camera_rotated=" << rotated_camera << " speed=" << speed
                    << " max_speed_error=" << max_speed_error << " one_plate=" << one_plate
                    << " two_plate=" << two_plate << '\n';
            }
        }
        std::cout << "PASS checks=" << checks << '\n';
    } catch (const std::exception& e) { std::cerr << "FAIL: " << e.what() << '\n'; return 1; }
}
