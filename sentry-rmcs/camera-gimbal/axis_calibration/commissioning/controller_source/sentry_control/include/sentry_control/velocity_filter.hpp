#pragma once

#include <cmath>

namespace sentry_control {
// Motor RPM is quantized. Apply only to control feedback, never the raw overspeed guard.
class VelocityFilter {
public:
    double update(double raw, double stamp, bool valid, double tau) {
        if (!valid || !std::isfinite(raw) || !std::isfinite(stamp)) {
            initialized_ = false;
            return 0.0;
        }
        const double dt = stamp - stamp_;
        if (tau <= 0.0 || !initialized_ || dt <= 0.0 || dt > 0.1)
            value_ = raw;
        else
            value_ += dt / (tau + dt) * (raw - value_);
        stamp_ = stamp;
        initialized_ = true;
        return value_;
    }
private:
    bool initialized_ = false;
    double stamp_ = 0.0, value_ = 0.0;
};
}  // namespace sentry_control
