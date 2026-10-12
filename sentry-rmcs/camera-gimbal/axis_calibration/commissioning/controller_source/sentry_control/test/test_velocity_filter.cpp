#include <gtest/gtest.h>
#include <sentry_control/velocity_filter.hpp>

using sentry_control::VelocityFilter;

TEST(VelocityFilter, DefaultBypassesExactly) {
    VelocityFilter f;
    EXPECT_DOUBLE_EQ(f.update(0.20944, 1.0, true, 0), 0.20944);
    EXPECT_DOUBLE_EQ(f.update(-0.10472, 1.004, true, 0), -0.10472);
}
TEST(VelocityFilter, SuppressesSingleRpmSpike) {
    VelocityFilter f;
    f.update(0, 1.0, true, .02);
    EXPECT_LT(f.update(.20944, 1.004, true, .02), .04);
    EXPECT_LT(f.update(0, 1.008, true, .02), .03);
}
TEST(VelocityFilter, FollowsSustainedMotion) {
    VelocityFilter f;
    f.update(0, 1.0, true, .02);
    double v = 0;
    for (int i = 1; i <= 25; ++i) v = f.update(.2, 1.0 + .004*i, true, .02);
    EXPECT_GT(v, .197);
    EXPECT_LT(v, .2);
}
TEST(VelocityFilter, InvalidAndStaleSamplesResetHistory) {
    VelocityFilter f;
    f.update(.2, 1.0, true, .02);
    EXPECT_DOUBLE_EQ(f.update(0, 1.004, false, .02), 0);
    EXPECT_DOUBLE_EQ(f.update(-.1, 1.008, true, .02), -.1);
    EXPECT_DOUBLE_EQ(f.update(.3, 1.2, true, .02), .3);
    EXPECT_DOUBLE_EQ(f.update(.1, 1.0, true, .02), .1);
}
