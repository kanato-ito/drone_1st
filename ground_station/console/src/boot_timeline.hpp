#pragma once

/// 起動画面から Flight の画面へ切り替わる動きの時間割。
/// 数はすべて「起動画面 実装仕様書」のもの。時計には触らず、時間を渡すと「その瞬間にどう描くか」を返す。

/// 文字のかたまりごとの濃さ。0 は見えない、1 はふつう。何もしなければ全部ふつうに出る。
struct Reveal {
    double head = 1;    ///< 1行目の drone と、2行目の状態
    double marks = 1;   ///< Attitude の見出し
    double first = 1;   ///< 画面の切り替えと Throttle
    double second = 1;  ///< Motors
    double third = 1;   ///< Battery
};

/// ある瞬間の描き方。0〜1 の値は、始まりが 0 で終わりが 1。
struct BootFrame {
    double log = 1;           ///< 起動中の文字（状態の行と点検ログ）の濃さ
    double logo_move = 0;     ///< ロゴが、元の場所から水平線の高さまで下りた割合
    double logo_height = 1;   ///< ロゴの縦の倍率
    bool logo_shown = true;
    bool line_shown = false;  ///< ロゴがつぶれてできる白い線
    double line_shrink = 0;   ///< 線の長さが、ロゴの幅から姿勢計の幅まで縮んだ割合
    double open = 0;          ///< 姿勢計が上下に開いた割合
    bool usual_keys = false;  ///< 一番下の行に、ふだんのキーの説明を出す
    Reveal reveal;
};

inline constexpr double kBootSwitchSeconds = 2.05;  ///< 切り替わりにかかる時間

/// seconds は、点検が全部終わってからの時間 [秒]。0 より前は起動中。
BootFrame boot_frame(double seconds);

/// だんだん速く、だんだん遅く（x は 0〜1）
double ease_in_out(double x);
