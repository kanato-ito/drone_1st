#pragma once

#include <optional>

/// Ctrl+C で終わってよいかを決める。飛行中かもしれないときは、もう一度押すまで終わらない。
class QuitConfirmation {
public:
    static constexpr double kWaitMs = 3000;  ///< もう一度押すのを待つ時間

    /// Ctrl+C が押された。終わってよければ true。
    bool press(double now_ms, bool may_be_flying) {
        if (!may_be_flying || asking(now_ms)) return true;
        asked_ms_ = now_ms;
        return false;
    }

    /// 「もう一度 Ctrl+C で終わります」と出している間か。
    bool asking(double now_ms) const { return asked_ms_ && now_ms - *asked_ms_ <= kWaitMs; }

private:
    std::optional<double> asked_ms_;
};
