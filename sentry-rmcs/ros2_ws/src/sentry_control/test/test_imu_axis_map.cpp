#include <gtest/gtest.h>
#include <sentry_control/imu_axis_map.hpp>

using sentry_control::checked_imu_axis_map;
using sentry_control::map_imu_raw;

TEST(ImuAxisMap, LegacySentryRotationIsPreserved) {
    const auto map = checked_imu_axis_map({2, -1, 3});
    EXPECT_EQ(map_imu_raw({100, 200, 300}, map), (std::array<int32_t, 3>{200, -100, 300}));
}

TEST(ImuAxisMap, CameraPitchStaysOnY) {
    const auto map = checked_imu_axis_map({1, 2, 3});
    EXPECT_EQ(map_imu_raw({0, -200, 0}, map), (std::array<int32_t, 3>{0, -200, 0}));
}

TEST(ImuAxisMap, InvertingMinimumInt16DoesNotWrap) {
    const auto map = checked_imu_axis_map({2, -1, 3});
    EXPECT_EQ(map_imu_raw({-32768, 0, 0}, map)[1], 32768);
}

TEST(ImuAxisMap, RejectsDuplicateAndOutOfRangeAxes) {
    EXPECT_THROW(checked_imu_axis_map({1, 1, 3}), std::invalid_argument);
    EXPECT_THROW(checked_imu_axis_map({0, 2, 3}), std::invalid_argument);
    EXPECT_THROW(checked_imu_axis_map({1, 2, 4}), std::invalid_argument);
    EXPECT_THROW(checked_imu_axis_map({1, 2}), std::invalid_argument);
}

TEST(ImuAxisMap, RejectsReflections) {
    EXPECT_THROW(checked_imu_axis_map({-1, 2, 3}), std::invalid_argument);
    EXPECT_THROW(checked_imu_axis_map({2, 1, 3}), std::invalid_argument);
}
