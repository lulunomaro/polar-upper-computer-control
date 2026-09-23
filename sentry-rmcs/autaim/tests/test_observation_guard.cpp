#include "../include/observation_guard.hpp"

#include <array>
#include <cassert>
#include <limits>
#include <vector>

struct Point { double x, y; };

int main() {
    using namespace rmcs::util;
    // Valid right-edge target was rejected when cx*2=1402.6 was used as width.
    const std::array<Point, 4> right {{{1350, 300}, {1380, 300}, {1380, 400}, {1350, 400}}};
    assert(armor_inside_image(right, 1440, 1080, 50));
    assert(!armor_inside_image(right, 1402, 1129, 50));
    // A bottom-edge target was incorrectly admitted with cy*2=1129.16.
    const std::array<Point, 4> bottom {{{500, 1000}, {600, 1000}, {600, 1060}, {500, 1060}}};
    assert(!armor_inside_image(bottom, 1440, 1080, 50));
    assert(armor_inside_image(bottom, 1402, 1129, 50));
    assert(!armor_inside_image(right, 0, 1080, 50));
    assert(!armor_inside_image(right, 1440, 1080, -1));
    auto invalid = right;
    invalid[2].x = std::numeric_limits<double>::quiet_NaN();
    assert(!armor_inside_image(invalid, 1440, 1080, 50));
    const std::vector<bool> accepted {false, true, false};
    assert(!accepted_armor_id(0, accepted));
    assert(accepted_armor_id(1, accepted));
    assert(!accepted_armor_id(2, accepted));
    assert(!accepted_armor_id(-1, accepted));
    assert(!accepted_armor_id(3, accepted));
    assert(std::abs(direct_armor_alpha(0.01, true) - 1.0 / 6) < 1e-12);
    assert(direct_armor_alpha(0.3, true) == 1);
    assert(direct_armor_alpha(0.2, true) == 1);
    assert(direct_armor_alpha(0.0, true) == 1);
    assert(direct_armor_alpha(-0.01, true) == 1);
    assert(direct_armor_alpha(std::numeric_limits<double>::quiet_NaN(), true) == 1);
    assert(direct_armor_alpha(0.01, false) == 1);
    // A target moving after a 300 ms gap must immediately replace the old point.
    assert(2.0 + direct_armor_alpha(0.3, true) * (4.0 - 2.0) == 4.0);
    // Constant-speed tracking: steady position lag equals velocity * tau.
    double horizontal = 0.0, vertical = 0.0;
    for (int i = 1; i <= 300; ++i) {
        const double measurement = i * .01;
        horizontal += direct_armor_alpha(.01, true, .02) * (measurement - horizontal);
        vertical += direct_armor_alpha(.01, true) * (measurement - vertical);
    }
    assert(std::abs((3.0 - horizontal) - .02) < 1e-6);
    assert(std::abs((3.0 - vertical) - .05) < 1e-6);
    assert(direct_armor_alpha(.3, true, .02) == 1.0);
}
