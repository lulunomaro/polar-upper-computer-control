#include <gtest/gtest.h>
#include <sentry_control/travel_velocity.hpp>
#include <limits>
using sentry_control::travel_velocity;

TEST(CameraTravel, CenterKeepsRequestedRate) {
    EXPECT_DOUBLE_EQ(travel_velocity(0., .8, -.7, .7), .8);
    EXPECT_DOUBLE_EQ(travel_velocity(0., -.8, -.7, .7), -.8);
}
TEST(CameraTravel, ApproachingEitherEdgeBrakes) {
    EXPECT_NEAR(travel_velocity(.65, .8, -.7, .7, .1), .4, 1e-10);
    EXPECT_NEAR(travel_velocity(-.65, -.8, -.7, .7, .1), -.4, 1e-10);
    EXPECT_DOUBLE_EQ(travel_velocity(.7, .8, -.7, .7), 0.);
    EXPECT_DOUBLE_EQ(travel_velocity(-.7, -.8, -.7, .7), 0.);
}
TEST(CameraTravel, RecoveryAwayFromEdgeIsAllowed) {
    EXPECT_DOUBLE_EQ(travel_velocity(.71, -.8, -.7, .7), -.8);
    EXPECT_DOUBLE_EQ(travel_velocity(-.71, .8, -.7, .7), .8);
    EXPECT_DOUBLE_EQ(travel_velocity(.71, .8, -.7, .7), 0.);
}
TEST(CameraTravel, InvalidFeedbackCannotGenerateVelocity) {
    EXPECT_DOUBLE_EQ(travel_velocity(std::numeric_limits<double>::quiet_NaN(), .8, -.7, .7), 0.);
    EXPECT_DOUBLE_EQ(travel_velocity(0., .8, .7, -.7), 0.);
}
