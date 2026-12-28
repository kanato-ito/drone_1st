#include "layout.hpp"

#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>

#include "instruments.hpp"

namespace {

constexpr int kRowsAbove = 5 + kAlertRows;  ///< 絵より上：上の2行、空き、理由と警告、見出しと空き
constexpr int kRowsBelow = 2;               ///< 絵より下：空きとキーの説明
constexpr int kMaxImageColumns = 44;
constexpr int kMinImageColumns = 16;
constexpr int kMinPanelColumns = 30;
constexpr int kMaxPanelColumns = 44;
constexpr int kBigPanelRows = 21;    ///< 大きな数字の欄に要る行の数
constexpr int kSmallPanelRows = 11;  ///< ふつうの数字の欄に要る行の数

ImageSize choose_image_size(const TerminalSize& terminal, int max_columns, int max_rows) {
    // 1列ぶんの幅に対して、絵が何行ぶんの高さになるか
    const double rows_per_column =
        terminal.cell_width / terminal.cell_height * InstrumentPainter::kHeight / InstrumentPainter::kWidth;
    ImageSize size;
    size.columns = std::clamp(max_columns, kMinImageColumns, kMaxImageColumns);
    size.rows = static_cast<int>(std::lround(size.columns * rows_per_column));
    if (size.rows > max_rows) {  // 縦が足りなければ小さくする
        size.rows = max_rows;
        size.columns = static_cast<int>(std::lround(size.rows / rows_per_column));
    }
    size.width_px = std::clamp(static_cast<int>(size.columns * terminal.cell_width), 64, 1200);
    return size;
}

}  // namespace

TerminalSize TerminalSize::now() {
    TerminalSize size;
    winsize w{};
    if (ioctl(STDOUT_FILENO, TIOCGWINSZ, &w) != 0 || w.ws_col == 0 || w.ws_row == 0) return size;
    size.columns = w.ws_col;
    size.rows = w.ws_row;
    if (w.ws_xpixel > 0 && w.ws_ypixel > 0) {
        size.cell_width = static_cast<double>(w.ws_xpixel) / w.ws_col;
        size.cell_height = static_cast<double>(w.ws_ypixel) / w.ws_row;
    }
    return size;
}

Layout choose_layout(const TerminalSize& terminal, bool details) {
    Layout layout;
    layout.text_columns = std::max(terminal.columns - kLeftMargin - kRightMargin, 1);
    const int rows = terminal.rows - kRowsAbove - kRowsBelow - (details ? kDetailRows : 0);
    layout.instruments = !details || rows >= kSmallPanelRows;
    layout.image = choose_image_size(terminal, layout.text_columns - kPanelGap - kMinPanelColumns, std::max(rows, 6));
    layout.panel_columns =
        std::clamp(layout.text_columns - layout.image.columns - kPanelGap, kMinPanelColumns, kMaxPanelColumns);
    layout.big_panel = rows >= kBigPanelRows;
    return layout;
}

BootLayout choose_boot_layout(const TerminalSize& terminal, int check_rows) {
    // 広い窓での大きさ（仕様書の値）
    constexpr double kLogoTop = 0.94, kLogoRows = 8.25, kLogoColumns = 78;
    constexpr int kLogoArea = 10;         // ロゴと、その上下の空き
    constexpr double kMinLogoRows = 3;    // これより小さいと読めない
    constexpr int kOtherRows = 4;         // 状態、合格した数、今していること、キーの説明

    BootLayout layout;
    const double fit = std::clamp((terminal.columns - kLeftMargin - kRightMargin) / kLogoColumns, 0.0, 1.0);
    layout.logo_rows = kLogoRows * fit;
    const int spare = std::max(terminal.rows - kOtherRows - check_rows, 0);
    // ロゴに要る行を先に取り、余りを空き行に回す
    const int tight = std::min(static_cast<int>(std::ceil(layout.logo_rows)), spare);
    int rest = spare - tight;
    const auto take = [&rest](int most) {
        const int taken = std::min(rest, most);
        rest -= taken;
        return taken;
    };
    layout.gap_below_state = take(1);
    layout.gap_above_checks = take(1);
    layout.state_row = tight + take(kLogoArea - tight);
    layout.logo_rows = std::min(layout.logo_rows, static_cast<double>(tight));
    if (layout.logo_rows < kMinLogoRows) {
        layout.logo_rows = 0;
        layout.state_row = 0;
    }
    layout.logo_columns = kLogoColumns * layout.logo_rows / kLogoRows;
    layout.logo_top = std::min(kLogoTop, (layout.state_row - layout.logo_rows) / 2);
    return layout;
}
