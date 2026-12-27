#pragma once

/// 起動してすぐに、ロゴだけを出す時間を数える。時刻は引数で渡すので、待たずに試験できる。
///
/// この間につながりの始まりの表示（「通信係を起動しています…」など）が落ち着くので、それが一瞬出て消えることがない。
/// ただし、すぐ見せるべき知らせ（urgent）があれば、その場でロゴをやめる。一度やめたら、もう出さない。
class Splash {
public:
    static constexpr double kShowMs = 1500;

    explicit Splash(double start_ms = 0) : start_ms_(start_ms) {}

    /// ロゴを出すなら true。1コマに1回呼ぶ。
    bool showing(double now_ms, bool urgent) {
        if (urgent || now_ms - start_ms_ >= kShowMs) done_ = true;
        return !done_;
    }

private:
    double start_ms_;
    bool done_ = false;
};
