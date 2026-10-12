#pragma once
// Diagnostics only. Included only when RMCS_CAUSAL_STATE_TRACE is explicitly set.
#include <atomic>
#include <cstdint>
#include <limits>
namespace rmcs::audit {
inline auto new_instance() noexcept -> std::uint64_t {
    static std::atomic<std::uint64_t> next{0};
    auto old=next.load(std::memory_order_relaxed);
    while(old!=std::numeric_limits<std::uint64_t>::max())
        if(next.compare_exchange_weak(old,old+1,std::memory_order_relaxed)) return old+1;
    return 0; // unavailable; no recycled identity
}
struct State {
    std::uint64_t instance=0,basis=0,commits=0;
    bool valid=true,trial=false;
    const char* reason="model_construction";
    void initialized() noexcept {
        if(basis==std::numeric_limits<std::uint64_t>::max()) valid=false;
        else ++basis;
    }
    void committed() noexcept {
        trial=false;
        if(commits==std::numeric_limits<std::uint64_t>::max()) valid=false;
        else ++commits;
    }
};
template<class F> struct OnExit { F f; ~OnExit() noexcept { f(); } };
}
