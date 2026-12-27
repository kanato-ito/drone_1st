#pragma once

/// 窓の大きさから、計器の絵と右の欄の大きさを決める。

/// 端末の大きさ。画素が分からない端末では、1文字を 8×16 画素とみなす。
struct TerminalSize {
    int columns = 80;
    int rows = 24;
    double cell_width = 8;
    double cell_height = 16;

    static TerminalSize now();
};

/// 計器の絵の大きさ。
struct ImageSize {
    int columns = 0;
    int rows = 0;
    int width_px = 0;
};

struct Layout {
    bool instruments = true;  ///< 計器と右の欄を出す（細かい数字を出すと入らない窓では隠す）
    ImageSize image;
    int text_columns = 0;   ///< 左右の余白を除いた幅
    int panel_columns = 0;  ///< 右の欄の幅
    bool big_panel = false; ///< 右の欄に、大きな数字と太いバーを使う
};

inline constexpr int kLeftMargin = 2;
inline constexpr int kRightMargin = 2;
inline constexpr int kPanelGap = 4;     ///< 絵と右の欄の間
inline constexpr int kAlertRows = 2;    ///< 理由と警告の行の数。いつも空けておき、出ても下がずれないようにする
inline constexpr int kDetailRows = 13;  ///< 細かい数字の行の数（上の空き行も入れる）

Layout choose_layout(const TerminalSize& terminal, bool details);

/// 起動画面の並び。ロゴは絵なので、行の途中から始めてよい。
struct BootLayout {
    double logo_top = 0;      ///< ロゴの上端 [行]
    double logo_rows = 0;     ///< ロゴの高さ [行]。0 なら出さない
    double logo_columns = 0;  ///< ロゴの幅 [列]
    int state_row = 0;        ///< 状態の行（BOOTING …）
    int gap_below_state = 0;  ///< 状態の行の下の空き
    int gap_above_checks = 0; ///< 点検ログの上の空き
};

/// check_rows は点検ログの行の数。窓が小さければ、空きを詰め、次にロゴを縮め、それでも入らなければロゴを出さない。
BootLayout choose_boot_layout(const TerminalSize& terminal, int check_rows);

inline constexpr int kStateColumns = 11;          ///< 状態の行の、機体の状態（STANDBY など）の幅
inline constexpr const char* kLightGap = "   ";  ///< 状態の行の、表示灯の間
