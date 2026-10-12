#pragma once
#include "module/tracker/association_transaction.hpp"
#include <array>

namespace rmcs::util {
inline auto adjacent_recovery_eligible(std::size_t count, bool prior_consistent,
    bool original_accepted, bool original_regular, bool original_score_valid,
    bool t2_regular, bool t2_consistent) noexcept -> bool {
    return association_prior_eligible(count, prior_consistent) && original_accepted
        && original_regular && original_score_valid && t2_regular && !t2_consistent;
}
inline auto adjacent_anchor_eligible(int original, int candidate,
    const std::array<bool,4>& tried, bool left_visible, bool right_visible,
    bool left_projection_valid, bool right_projection_valid) noexcept -> bool {
    return original >= 0 && original < 4 && candidate >= 0 && candidate < 4
        && ((candidate-original+4)%4 == 1 || (candidate-original+4)%4 == 3)
        && !tried[candidate] && !left_visible && !right_visible
        && left_projection_valid && right_projection_valid;
}
inline auto adjacent_posterior_eligible(bool result, bool regular, bool valid_fit,
    bool same_mask, bool consistent, bool left_visible, bool right_visible,
    bool left_projection_valid, bool right_projection_valid) noexcept -> bool {
    return result && regular && valid_fit && same_mask && consistent
        && left_visible && right_visible && left_projection_valid && right_projection_valid;
}
inline auto adjacent_recovery_choice(std::span<const AssociationTrialScore> scores,
    std::size_t old_count, std::size_t t2_chosen) noexcept -> std::size_t {
    const auto winner = unique_association_dominator(scores);
    return winner && *winner >= old_count ? *winner : t2_chosen;
}
}
