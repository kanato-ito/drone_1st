#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <string>

#include "cg_types.hpp"
#include "flight_view.hpp"

/// 計器のどこまでを見せるか（0〜1）。起動画面から切り替わる間だけ使う。ふだんは全部 1。
struct InstrumentReveal {
    double open = 1;   ///< 姿勢計が、真ん中の線から上下に開いた割合
    double marks = 1;  ///< 姿勢計の目盛りと機体の印の濃さ
    double yaw = 1;    ///< ヨーの帯の濃さ
};

/// 計器の絵を描く：上に姿勢計、下にヨーの帯。操縦タブ（ControlView.swift）と同じ見た目。
///
/// 姿勢計は外から見た向き。
/// - ロール：黄色の機体の印が、実物と同じ向きに傾く（+ で右が下がる＝時計回り）。上の弧の目盛りは固定
/// - ピッチ：空と地面の境目が上下する（+ ＝機首下げで、境目が上がる）。横線の梯子は 10° ごと
/// - 弧の目盛り：橙が PID の取り上げ、赤が非常停止の傾き（機体の設定値）
/// ヨーの帯は、真ん中の三角が今の向き。+ は機首が左へ回る向きなので、目盛りの数は左ほど大きい。
/// 桃色はどちらも目標。ログが古いときは、暗くして「ログなし」と出す。
class InstrumentPainter {
public:
    /// 絵の大きさ。中では、この大きさの座標（左上が 0,0、y は下向き）で描く。
    static constexpr double kSide = 290;  ///< 姿勢計の1辺（ヨーの帯の幅も同じ）
    static constexpr double kGap = 10;
    static constexpr double kTapeHeight = 44;
    static constexpr double kWidth = kSide;
    static constexpr double kHeight = kSide + kGap + kTapeHeight;
    static constexpr double kHorizonWidth = 2;  ///< 空と地面の境目の線の太さ

    /// 幅が width 画素のときの高さ [画素]。
    static int height_for(int width);

    InstrumentPainter();

    /// RGBA（1画素4バイト）の置き場所に描く。大きさは width × height_for(width) × 4 バイト。
    void paint(const std::optional<Telemetry>& telemetry, const Limits& limits, int width,
               std::span<std::uint8_t> rgba) const;

    /// 用意してある絵の (0, 0) から、上の大きさの座標で描く。
    void draw(CGContextRef c, const std::optional<Telemetry>& telemetry, const Limits& limits,
              const InstrumentReveal& reveal = {}) const;

private:
    void attitude_indicator(CGContextRef c, const Telemetry& t, const Limits& limits,
                            const InstrumentReveal& reveal) const;
    void horizon(CGContextRef c, double horizon_y) const;
    void target_horizon(CGContextRef c, const Telemetry& t) const;
    void ladder(CGContextRef c, double horizon_y) const;
    void roll_scale(CGContextRef c, const Limits& limits) const;
    void yaw_tape(CGContextRef c, const Telemetry& t) const;
    void yaw_ticks(CGContextRef c, double yaw_deg) const;
    void no_log(CGContextRef c) const;

    Font small_font_;
    Font small_medium_font_;
    Font small_bold_font_;
    Font large_bold_font_;
};
