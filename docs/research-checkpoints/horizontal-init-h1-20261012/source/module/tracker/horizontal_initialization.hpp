#pragma once
#include <array>
#include <cmath>
#include <limits>
#include <optional>
namespace rmcs::util {
struct HorizontalInitialCenter { std::array<double,3> center; std::array<double,3> direction; };
// Project the old initialization direction onto the represented horizontal
// radius constraint. No physical center/radius is inferred by this operation.
inline auto horizontal_initial_center(const std::array<double,3>& translation,
    const std::array<double,3>& direction, double radius) noexcept
    -> std::optional<HorizontalInitialCenter> {
    if (!std::isfinite(radius) || radius <= 0) return std::nullopt;
    for (double v : translation) if (!std::isfinite(v)) return std::nullopt;
    for (double v : direction) if (!std::isfinite(v)) return std::nullopt;
    const double horizontal = std::hypot(direction[0], direction[1]);
    const double magnitude = std::hypot(horizontal, direction[2]);
    if (!std::isfinite(horizontal) || !std::isfinite(magnitude)
        || !(horizontal > 32 * std::numeric_limits<double>::epsilon() * magnitude))
        return std::nullopt;
    HorizontalInitialCenter result {
        translation, {direction[0]/horizontal, direction[1]/horizontal, 0.0}};
    result.center[0] += radius * result.direction[0];
    result.center[1] += radius * result.direction[1];
    for (double v : result.center) if (!std::isfinite(v)) return std::nullopt;
    return result;
}
}
