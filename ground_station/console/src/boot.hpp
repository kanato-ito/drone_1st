#pragma once

#include <optional>

#include "boot_timeline.hpp"
#include "preflight.hpp"

/// 起動画面の進み方：点検 → Flight への切り替わり（2.05 秒） → 終わり。
/// 時刻は引数で渡すので、待たずに試験できる。一度終わったら、もう出さない。
class Boot {
public:
    Boot() = default;  ///< 終わった状態
    explicit Boot(double start_ms) : showing_(true), start_ms_(start_ms), now_ms_(start_ms), preflight_(start_ms) {}

    /// 1コマに1回呼ぶ。urgent（非常停止・飛行中かもしれない など）なら、その場でやめる。
    /// 切り替わりの途中で点検の条件が崩れたときも、警告が隠れないようにすぐやめる。
    void update(const LinkState& link, bool urgent, double now_ms) {
        if (!showing_) return;
        now_ms_ = now_ms;
        preflight_.update(link, now_ms);
        if (urgent || (ready_ms_ && !preflight_.all_passed())) return leave();
        if (!ready_ms_ && preflight_.all_passed()) ready_ms_ = now_ms;
        if (switch_seconds() >= kBootSwitchSeconds) showing_ = false;
    }

    /// 残りを飛ばして終わる。
    void leave() {
        cut_short_ = cut_short_ || showing_;
        showing_ = false;
    }

    bool showing() const { return showing_; }
    bool switching() const { return showing_ && ready_ms_.has_value(); }  ///< Flight へ切り替わる途中
    bool cut_short() const { return cut_short_; }  ///< 動きを最後まで見せずに終わった

    double seconds() const { return (now_ms_ - start_ms_) / 1000; }  ///< 起動してからの時間
    double switch_seconds() const { return ready_ms_ ? (now_ms_ - *ready_ms_) / 1000 : -1; }  ///< 起動中は負
    BootFrame frame() const { return showing_ ? boot_frame(switch_seconds()) : boot_frame(kBootSwitchSeconds); }
    const Preflight& preflight() const { return preflight_; }

private:
    bool showing_ = false;
    bool cut_short_ = false;
    double start_ms_ = 0;
    double now_ms_ = 0;
    std::optional<double> ready_ms_;  ///< 点検が全部終わった時刻
    Preflight preflight_;
};
