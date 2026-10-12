#pragma once

#include <array>
#include <cstdint>
#include <cstdlib>
#include <stdexcept>
#include <vector>

namespace sentry_control {

// Signed one-based raw axis numbers, e.g. {2,-1,3}: body=(raw_y,-raw_x,raw_z).
// Only proper rotations are permitted: reflecting one axis is not a frame rotation.
inline std::array<int, 3> checked_imu_axis_map(const std::vector<int64_t>& values) {
    if (values.size() != 3)
        throw std::invalid_argument("imu_axis_map requires three signed axes");
    std::array<int, 3> map{};
    std::array<bool, 3> seen{};
    int sign_product = 1;
    for (int i = 0; i < 3; ++i) {
        if (values[i] == 0 || values[i] < -3 || values[i] > 3)
            throw std::invalid_argument("imu_axis_map axes must be +/-1, +/-2, +/-3");
        map[i] = static_cast<int>(values[i]);
        const int axis = std::abs(map[i]) - 1;
        if (seen[axis])
            throw std::invalid_argument("imu_axis_map axes must be distinct");
        seen[axis] = true;
        sign_product *= map[i] < 0 ? -1 : 1;
    }
    int inversions = 0;
    for (int i = 0; i < 3; ++i)
        for (int j = i + 1; j < 3; ++j)
            inversions += std::abs(map[i]) > std::abs(map[j]);
    if (sign_product * (inversions % 2 ? -1 : 1) != 1)
        throw std::invalid_argument("imu_axis_map must be a right-handed rotation");
    return map;
}

inline std::array<int32_t, 3> map_imu_raw(const std::array<int16_t, 3>& raw,
                                       const std::array<int, 3>& map) {
    std::array<int32_t, 3> result{};
    for (int i = 0; i < 3; ++i) {
        const int32_t value = raw[std::abs(map[i]) - 1];
        result[i] = map[i] < 0 ? -value : value;
    }
    return result;
}

} // namespace sentry_control
