#pragma once

#include <chrono>

/// 今の時刻 [ms]。止まったり戻ったりしない時計で、差だけに意味がある。
inline double now_ms() {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return std::chrono::duration<double, std::milli>(now).count();
}
