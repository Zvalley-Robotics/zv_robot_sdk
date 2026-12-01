#pragma once

#include <algorithm>
#include <chrono>
#include <csignal>
#include <thread>

namespace example
{

namespace detail
{
inline volatile std::sig_atomic_t stop_requested = 0;
inline void HandleStopSignal(int) { stop_requested = 1; }
}  // namespace detail

inline void InstallStopHandler()
{
    std::signal(SIGINT, detail::HandleStopSignal);
    std::signal(SIGTERM, detail::HandleStopSignal);
}

inline bool StopRequested() { return detail::stop_requested != 0; }

template <typename Predicate>
bool WaitFor(std::chrono::milliseconds timeout, Predicate ready,
             std::chrono::milliseconds poll_interval = std::chrono::milliseconds(20))
{
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!StopRequested()) {
        if (ready()) {
            return true;
        }
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            return false;
        }
        std::this_thread::sleep_until(std::min(now + poll_interval, deadline));
    }
    return false;
}

inline void SleepFor(std::chrono::milliseconds duration)
{
    WaitFor(
        duration, [] { return false; }, std::chrono::milliseconds(10));
}

}  // namespace example
