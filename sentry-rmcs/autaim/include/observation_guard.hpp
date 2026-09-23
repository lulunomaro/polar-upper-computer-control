#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace rmcs::util {

// Intrinsic principal points are not image dimensions (off-centre calibration
// is normal). Check every corner, including NaNs, against the captured frame.
template <class Corners>
auto armor_inside_image(const Corners& corners, int width, int height, double margin) -> bool {
    if (width <= 0 || height <= 0 || !std::isfinite(margin) || margin < 0.0) return false;
    for (const auto& p : corners) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y)
            || p.x < margin || p.x > width - 1.0 - margin
            || p.y < margin || p.y > height - 1.0 - margin) return false;
    }
    return true;
}

// Armor3d::id is the index in the unfiltered PnP input. Preserve that mapping
// when the corresponding 2D armor is rejected by color, genre or image bounds.
template <class Mask>
auto accepted_armor_id(int id, const Mask& accepted) -> bool {
    return id >= 0 && static_cast<std::size_t>(id) < accepted.size() && accepted[id];
}

// A discontinuity must start from the new measurement, never retain the old
// point while giving it a fresh timestamp. The caller selects the axis's lag.
inline auto direct_armor_alpha(double dt, bool same_target, double tau = 0.05) -> double {
    if (!same_target || !std::isfinite(dt) || dt <= 0.0 || dt >= 0.2
        || !std::isfinite(tau) || tau <= 0.0) return 1.0;
    return dt / (tau + dt);
}

} // namespace rmcs::util
