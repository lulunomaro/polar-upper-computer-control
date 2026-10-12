#include "utility/math/projection_jacobian.hpp"
#include <opencv2/calib3d.hpp>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
int checks = 0;
auto check(bool ok, const char* what) -> void {
    ++checks;
    if (!ok) throw std::runtime_error(what);
}
auto project(const Eigen::Vector3d& point, const std::array<double, 5>& d) -> Eigen::Vector2d {
    const cv::Matx33d camera { 1722.231837421459, 0.0, 701.3056440882832,
        0.0, 1724.876404292754, 564.5821718351237, 0.0, 0.0, 1.0 };
    std::vector<cv::Point2d> result;
    cv::projectPoints(std::vector<cv::Point3d> { { point.x(), point.y(), point.z() } },
        cv::Vec3d {}, cv::Vec3d {}, camera, d, result);
    return { result[0].x, result[0].y };
}
}
int main() {
    try {
        constexpr double fx = 1722.231837421459, fy = 1724.876404292754;
        const std::array<double, 5> calibration {
            -.064232403853946, -.087667493884102, 0.0, 0.0, .792381808294582 };
        double max_fixed_error = 0.0, max_old_error = 0.0, max_old_error_at_2_5m = 0.0;
        for (const auto& d : { std::array<double, 5> {}, calibration,
                 std::array<double, 5> { -.1, .02, .003, -.004, .01 } }) {
            for (double z : { 0.1, 0.5, 2.5, 8.0 }) {
                for (double x : { -.35, 0.0, .3 }) {
                    for (double y : { -.25, 0.0, .2 }) {
                        const Eigen::Vector3d p { x * z, y * z, z };
                        auto expected = Eigen::Matrix<double, 2, 3> {};
                        constexpr double epsilon = 1e-5;
                        for (int axis = 0; axis < 3; ++axis) {
                            auto plus = p, minus = p;
                            plus[axis] += epsilon; minus[axis] -= epsilon;
                            expected.col(axis) = (project(plus, d) - project(minus, d)) / (2.0 * epsilon);
                        }
                        const auto actual = rmcs::util::projection_jacobian(p, fx, fy, d);
                        check(actual.has_value(), "valid camera point has a derivative");
                        const auto error = (*actual - expected).cwiseAbs().maxCoeff();
                        max_fixed_error = std::max(max_fixed_error, error);
                        check(error < 1e-3, "distorted derivative matches OpenCV finite differences");
                        Eigen::Matrix<double, 2, 3> pinhole;
                        pinhole << fx / z, 0.0, -fx * x / z, 0.0, fy / z, -fy * y / z;
                        if (d == std::array<double, 5> {})
                            check((*actual - pinhole).cwiseAbs().maxCoeff() < 1e-10,
                                "zero distortion preserves the existing pinhole derivative");
                        if (d == calibration) {
                            const double old_error = (pinhole - expected).cwiseAbs().maxCoeff();
                            max_old_error = std::max(max_old_error, old_error);
                            if (z == 2.5) max_old_error_at_2_5m = std::max(max_old_error_at_2_5m, old_error);
                        }
                    }
                }
            }
        }
        check(max_old_error > 100.0, "calibration regression detects the omitted distortion derivative");
        check(!rmcs::util::projection_jacobian({ 0, 0, -.1 }, fx, fy, calibration), "behind-camera point rejected");
        check(!rmcs::util::projection_jacobian({ 0, 0, .09 }, fx, fy, calibration), "original minimum depth retained");
        check(!rmcs::util::projection_jacobian({ 0, 0, std::numeric_limits<double>::infinity() }, fx, fy, calibration), "nonfinite point rejected");
        auto bad = calibration; bad[0] = std::numeric_limits<double>::quiet_NaN();
        check(!rmcs::util::projection_jacobian({ .1, .1, 1 }, fx, fy, bad), "nonfinite distortion rejected");
        std::cout << "PASS checks=" << checks << " max_fixed_error=" << max_fixed_error
                  << " max_original_pinhole_error=" << max_old_error
                  << " max_original_error_at_2_5m=" << max_old_error_at_2_5m << '\n';
    } catch (const std::exception& e) { std::cerr << "FAIL: " << e.what() << '\n'; return 1; }
}
