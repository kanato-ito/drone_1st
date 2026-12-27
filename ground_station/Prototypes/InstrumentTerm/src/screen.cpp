#include "screen.hpp"

#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <format>

#include "instruments.hpp"

using ftxui::color;
using ftxui::Color;
using ftxui::Element;
using ftxui::hbox;
using ftxui::text;
using ftxui::vbox;

namespace {

constexpr int kImageTop = 10;     ///< 絵より上の行の数（ロゴから見出しまで）
constexpr int kRowsBelow = 4;     ///< 絵より下に残す行の数
constexpr int kLeftMargin = 2;
constexpr int kPanelGap = 4;      ///< 絵と右の欄の間
constexpr int kPanelColumns = 30; ///< 右の欄に残す幅

Element heading(const std::string& t) { return text(t) | ftxui::bold | color(Color::Palette256(205)); }
Element label(const std::string& t) { return text(t) | color(Color::Palette256(244)); }
Element value(const std::string& t) { return text(t) | color(Color::Palette256(252)); }
Element dim_text(const std::string& t) { return text(t) | color(Color::Palette256(60)); }
Element warning(const std::string& t) { return text(t) | color(Color::Palette256(196)); }

/// 青→紫→桃色のロゴ
Element logo() {
    const auto gradient = ftxui::LinearGradient()
                              .Angle(0)
                              .Stop(Color::RGB(66, 133, 244), 0.0F)
                              .Stop(Color::RGB(168, 85, 247), 0.33F)
                              .Stop(Color::RGB(217, 70, 239), 0.67F)
                              .Stop(Color::RGB(219, 60, 140), 1.0F);
    const Element art = vbox({
        text("█▀▄ █▀▄ █▀█ █▄ █ █▀▀"),
        text("█ █ █▀▄ █ █ █ ▀█ █▀▀"),
        text("▀▀  ▀ ▀ ▀▀▀ ▀  ▀ ▀▀▀"),
    });
    return hbox({art | color(gradient), ftxui::filler()});
}

/// 0〜1 を10個の四角で表す。
Element bar(double ratio) {
    const int filled = static_cast<int>(std::lround(std::clamp(ratio, 0.0, 1.0) * 10));
    std::string on, off;
    for (int i = 0; i < 10; ++i) (i < filled ? on : off) += "█";
    return hbox({text(on) | color(Color::RGB(208, 200, 255)), text(off) | color(Color::RGB(58, 58, 74))});
}

Element motors(const Attitude& a) {
    std::vector<Element> lines = {hbox({heading("Motors"), dim_text("  (dummy)")})};
    for (int i = 0; i < 4; ++i) {
        const double roll_sign = i < 2 ? 1 : -1;
        const double pitch_sign = i % 2 == 0 ? 1 : -1;
        const double duty = 0.30 + 0.12 * roll_sign * a.roll + 0.10 * pitch_sign * a.pitch;
        lines.push_back(hbox({label(std::format("M{} ", i + 1)), bar(duty / 0.6), value(std::format(" {:.2f}", duty))}));
    }
    return vbox(lines);
}

Element measurements(const ScreenState& state, const Stats& stats) {
    const int height = InstrumentPainter::height_for(state.image.width_px);
    std::vector<Element> lines = {
        hbox({heading("Measure"), dim_text(std::format("  shm  {}x{} px", state.image.width_px, height))}),
        hbox({label("fps   "), value(std::format("{:5.1f}", stats.actual_fps())), dim_text(std::format(" / {}", state.fps))}),
        hbox({label("render"), value(std::format("{:5.1f} ms", stats.render.last()))}),
        hbox({label("reply "), value(std::format("{:5.1f} ms", stats.reply.last()))}),
        hbox({label("skip  "), value(std::to_string(stats.skipped)), label("  err "), value(std::to_string(stats.errors))}),
    };
    if (stats.errors > 0) lines.push_back(warning(stats.last_error));
    return vbox(lines);
}

/// 絵のための空き地
Element image_area(const ImageSize& size, ftxui::Box& box) {
    return text("") | ftxui::size(ftxui::WIDTH, ftxui::EQUAL, size.columns) |
           ftxui::size(ftxui::HEIGHT, ftxui::EQUAL, size.rows) | ftxui::reflect(box);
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

ImageSize choose_image_size(const TerminalSize& terminal) {
    // 1列ぶんの幅に対して、絵が何行ぶんの高さになるか
    const double rows_per_column =
        terminal.cell_width / terminal.cell_height * InstrumentPainter::kHeight / InstrumentPainter::kWidth;
    // 横 44 文字ぶん。縦が足りなければ小さくする
    ImageSize size;
    size.columns = std::clamp(terminal.columns - kLeftMargin - kPanelGap - kPanelColumns, 16, 44);
    size.rows = static_cast<int>(std::lround(size.columns * rows_per_column));
    const int max_rows = std::max(terminal.rows - kImageTop - 1 - kRowsBelow, 6);
    if (size.rows > max_rows) {
        size.rows = max_rows;
        size.columns = static_cast<int>(std::lround(size.rows / rows_per_column));
    }
    size.width_px = std::clamp(static_cast<int>(size.columns * terminal.cell_width), 64, 1200);
    return size;
}

Element build_screen(const ScreenState& state, const Stats& stats, ftxui::Box& image_box) {
    const Element panel = vbox({motors(state.attitude), text(""), measurements(state, stats)});
    const std::string pause = state.paused ? "resume" : "pause";
    const Element keys = state.too_small ? warning("ウィンドウが小さくて計器を出せません")
                                         : dim_text("q: quit | +/-: fps | space: " + pause);
    const Element content = vbox({
        text(""),
        logo(),
        dim_text("Instruments in the terminal · C++ prototype · dummy data"),
        text(""),
        hbox({text("▶ [1] Flight") | ftxui::bold | color(Color::Palette256(135)), dim_text("   [2] Params   [3] Settings")}),
        text(""),
        heading("Attitude"),
        text(""),
        hbox({image_area(state.image, image_box), text(std::string(kPanelGap, ' ')), panel}),
        ftxui::filler(),
        keys,
    });
    return hbox({text(std::string(kLeftMargin, ' ')), content | ftxui::flex});
}
