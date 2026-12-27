#pragma once

#include <string>
#include <vector>

/// 今の時刻 [ms]。止まったり戻ったりしない時計で、差だけに意味がある。
double now_ms();

/// このアプリが使った CPU の時間 [秒]。
double cpu_seconds();

/// 測った値の集まり [ms]。
class Samples {
public:
    void add(double value) { values_.push_back(value); }
    double last() const { return values_.empty() ? 0 : values_.back(); }
    /// 平均・95%・最大を1行にする。
    std::string summary() const;

private:
    std::vector<double> values_;
};

/// 測った結果。条件を変えたら作り直す。
struct Stats {
    Samples render;    ///< 共有メモリを作って、計器を描く時間
    Samples write;     ///< 画像の命令を書く時間
    Samples reply;     ///< 書き始めてから、ターミナルの返事が届くまで（画面に光るまでではない）
    Samples interval;  ///< 画像を出した間隔
    int frames = 0;
    int skipped = 0;  ///< 前の画像の返事がまだで、休んだ数
    int errors = 0;
    std::string last_error;
    double started_ms = now_ms();
    double cpu_at_start = cpu_seconds();

    void add_error(const std::string& reason);
    double elapsed_seconds() const { return (now_ms() - started_ms) / 1000; }
    double actual_fps() const;
    /// 終わったときに出す結果。
    std::string report(int target_fps) const;
};
