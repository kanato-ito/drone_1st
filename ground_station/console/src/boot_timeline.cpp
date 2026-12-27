#include "boot_timeline.hpp"

#include <algorithm>
#include <cmath>

namespace {

/// 1つの動きの、始まりと終わり [秒]
struct Span {
    double begin, end;

    /// 進み具合。始まる前は 0、終わったあとは 1
    double progress(double seconds) const { return std::clamp((seconds - begin) / (end - begin), 0.0, 1.0); }
};

constexpr Span kFade{0.35, 0.60};    ///< 起動中の文字が消える
constexpr Span kMove{0.45, 0.80};    ///< ロゴが下りる
constexpr Span kSquash{0.80, 1.00};  ///< ロゴがつぶれる。同じ間に、上の2行が出る
constexpr Span kShrink{0.95, 1.20};  ///< 線が縮む
constexpr Span kOpen{1.20, 1.60};    ///< 姿勢計が開く
constexpr Span kMarks{1.50, 1.80};   ///< 姿勢計の目盛り
constexpr Span kFirst{1.60, 1.85};
constexpr Span kSecond{1.70, 1.95};
constexpr Span kThird{1.80, kBootSwitchSeconds};

/// 速く始まって、だんだん遅く
double ease_out(double x) { return 1 - std::pow(1 - x, 3); }

}  // namespace

double ease_in_out(double x) { return x < 0.5 ? 4 * x * x * x : 1 - std::pow(2 - 2 * x, 3) / 2; }

BootFrame boot_frame(double seconds) {
    const double squash = std::pow(kSquash.progress(seconds), 2);
    BootFrame f;
    f.log = 1 - kFade.progress(seconds);
    f.logo_move = ease_in_out(kMove.progress(seconds));
    f.logo_height = std::max(0.015, 1 - squash);
    f.logo_shown = squash < 1;
    f.line_shrink = ease_in_out(kShrink.progress(seconds));
    f.open = ease_in_out(kOpen.progress(seconds));
    f.line_shown = squash > 0.8 && f.open < 0.05;
    f.usual_keys = seconds >= kThird.begin;
    f.reveal = {.head = kSquash.progress(seconds),
                .marks = kMarks.progress(seconds),
                .first = ease_out(kFirst.progress(seconds)),
                .second = ease_out(kSecond.progress(seconds)),
                .third = ease_out(kThird.progress(seconds))};
    return f;
}
