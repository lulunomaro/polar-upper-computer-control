#pragma once
#include <algorithm>
#include <cmath>

namespace sentry_control {
// Slow only toward the nearby boundary; motion back into the travel remains free.
inline double travel_velocity(double position, double velocity, double lower, double upper,
                              double braking_zone = 0.17453292519943295) {
    if (!std::isfinite(position) || !std::isfinite(velocity) || !std::isfinite(lower) ||
        !std::isfinite(upper) || !std::isfinite(braking_zone) || lower >= upper || braking_zone <= 0.)
        return 0.;
    const double remaining = velocity >= 0. ? upper - position : position - lower;
    return velocity * std::clamp(remaining / braking_zone, 0., 1.);
}
}
