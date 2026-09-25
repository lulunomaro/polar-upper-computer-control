#pragma once

#include <chrono>
#include <filesystem>
#include <system_error>

namespace rmcs::debug {

/// 串流暂停开关（播放页「暂停串流」按钮 <-> 自瞄进程）。
///
/// 为什么用文件而不用 ROS 参数：
///   GStreamer 管线在 rmcs_executor 进程内，而播放页的 HTTP
///   服务是另一个宿主进程；文件是两边都能碰到的最短路径，
///   不需重启、不需新建节点。
///
/// 为什么不直接关掉 session：暂停只是跳过编码，管线保持打开，
/// 恢复时下一帧就继续推流，不需重新协商/CMake。
///
/// 检查带 200ms 缓存（thread_local，天然无锁），避免每帧一次 stat 系统调用。
inline constexpr auto kStreamPauseFlagPath = "/tmp/autoaim/stream/pause";

inline auto stream_paused() noexcept -> bool {
    thread_local auto last_check = std::chrono::steady_clock::time_point {};
    thread_local auto cached     = false;
    const auto now               = std::chrono::steady_clock::now();
    if (now - last_check >= std::chrono::milliseconds { 200 }) {
        last_check     = now;
        auto ec        = std::error_code {};
        cached         = std::filesystem::exists(kStreamPauseFlagPath, ec);
    }
    return cached;
}

} // namespace rmcs::debug
