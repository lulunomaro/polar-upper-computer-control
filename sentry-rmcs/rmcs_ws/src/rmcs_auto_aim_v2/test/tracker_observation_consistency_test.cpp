#include "module/tracker/observation_consistency.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>

int main() {
    using rmcs::util::posterior_observation_consistent;
    int checks = 0;
    const auto check = [&](bool ok, const char* message) {
        ++checks; if (!ok) throw std::runtime_error(message);
    };
    try {
        check(posterior_observation_consistent({ 0, 0, 0, 0 }, 40), "zero residual passes");
        check(posterior_observation_consistent({ 10, 0, 0, 0 }, 40), "bounded residual passes");
        check(!posterior_observation_consistent({ 30, 0, 0, 0 }, 40), "inconsistent residual fails");
        const double boundary = std::sqrt(13.2767041359876 * 40.0);
        check(posterior_observation_consistent({ boundary * (1 - 1e-7), 0, 0, 0 }, 40), "just below energy boundary passes");
        check(!posterior_observation_consistent({ boundary * (1 + 1e-7), 0, 0, 0 }, 40), "just above energy boundary fails");
        check(posterior_observation_consistent({ 20, 0, 0, 0 }, 160)
            == posterior_observation_consistent({ 10, 0, 0, 0 }, 40), "variance scaling retained");
        for (double variance : { 0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                 std::numeric_limits<double>::infinity() })
            check(!posterior_observation_consistent({ 0, 0, 0, 0 }, variance), "invalid variance fails closed");
        for (int coordinate = 0; coordinate < 4; ++coordinate) {
            for (double bad : { std::numeric_limits<double>::quiet_NaN(),
                     std::numeric_limits<double>::infinity(), 1e308 }) {
                std::array<double, 4> residual {}; residual[coordinate] = bad;
                check(!posterior_observation_consistent(residual, 40), "bad coordinate fails closed");
            }
        }
        // Recorded accepted lightbars at exposure 0.4125 s. The final right
        // lightbar alone looks plausible; the preceding accepted left one does not.
        check(!posterior_observation_consistent({ 2.825, -23.336, -13.951, -17.709 }, 40),
            "recorded inconsistent earlier lightbar rejected");
        check(posterior_observation_consistent({ 12.274, .388, -4.921, 10.922 }, 40),
            "recorded last lightbar by itself is insufficient to reject the frame");
        std::cout << "PASS checks=" << checks << '\n';
    } catch (const std::exception& e) { std::cerr << "FAIL: " << e.what() << '\n'; return 1; }
}
