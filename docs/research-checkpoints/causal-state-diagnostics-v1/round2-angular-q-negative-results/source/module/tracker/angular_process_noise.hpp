#pragma once
// Research-only fixed-config prototype. All units/provenance in PREREGISTRATION.md.
namespace rmcs::angular_q_research {
inline constexpr double reference_period_s = 0.025;
inline constexpr double reference_angle_variance_rad2 = 1e-4;
inline constexpr double reference_rate_variance_rad2_s2 = 0.2;
inline constexpr double rate_spectral_density_rad2_s3 =
    reference_rate_variance_rad2_s2 / reference_period_s;
inline constexpr double angle_spectral_density_rad2_s =
    (reference_angle_variance_rad2 - reference_rate_variance_rad2_s2 *
     reference_period_s * reference_period_s / 3.0) / reference_period_s;
static_assert(rate_spectral_density_rad2_s3 >= 0.0);
static_assert(angle_spectral_density_rad2_s >= 0.0);
struct Covariance { double aa, aw, ww; };
// Caller contract: finite nonnegative seconds; no change to mean F or state.
inline constexpr Covariance covariance(double dt_s) noexcept {
    return {
        angle_spectral_density_rad2_s * dt_s +
            rate_spectral_density_rad2_s3 * dt_s * dt_s * dt_s / 3.0,
        rate_spectral_density_rad2_s3 * dt_s * dt_s / 2.0,
        rate_spectral_density_rad2_s3 * dt_s,
    };
}
}
