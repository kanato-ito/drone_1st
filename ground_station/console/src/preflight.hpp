#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "link_client.hpp"

/// 起動画面の点検。端末にも時計にも触らない（今の時刻は引数で渡す）。

/// 点検の項目。上から順に確かめる。
enum class CheckId { link_app, gamepad, sticks, estop, drone, imu, params, battery, motors, standby };

/// 点検ログの1行
struct CheckLine {
    enum class State { waiting, checking, passed, caution };  ///< [--] [..] [ok] [!!]

    State state = State::waiting;
    std::string name;
    std::string result;  ///< 点検中の表示か、合格後の値
    std::string reason;  ///< 進まない理由や注意（日本語）。無ければ空
};

/// 上から続けて合格している数を数える。
///
/// 全部つながっていても読めるように、1項目進むごとに少し間を空ける。条件を満たす前に合格にすることはない。
/// 一度合格した項目でも、条件が崩れたらそこまで戻る。
class Preflight {
public:
    static constexpr double kStepMs = 150;     ///< 1項目進むごとの間（提案）
    static constexpr double kStuckMs = 2000;   ///< これだけ進まなければ、理由を出す（提案）

    Preflight() = default;
    explicit Preflight(double start_ms) : changed_ms_(start_ms) {}

    /// 1コマに1回呼ぶ。
    void update(const LinkState& link, double now_ms);

    static std::size_t total();
    std::size_t passed_count() const { return passed_; }
    bool passed(CheckId id) const { return static_cast<std::size_t>(id) < passed_; }
    bool all_passed() const { return passed_ == total(); }

    /// 大きく出す文。"Connecting to the drone" など。全部終われば "Ready"
    std::string headline() const;
    const std::vector<CheckLine>& lines() const { return lines_; }

private:
    std::size_t passed_ = 0;
    double changed_ms_ = 0;  ///< 合格の数が最後に変わった時刻
    std::vector<CheckLine> lines_;
};
