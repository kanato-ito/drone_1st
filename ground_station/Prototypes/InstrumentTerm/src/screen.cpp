#include "screen.hpp"

#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <format>

#include "big_text.hpp"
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
constexpr int kRightMargin = 2;
constexpr int kMinPanelColumns = 30; ///< 右の欄に必ず残す幅
constexpr int kMaxPanelColumns = 44;
constexpr int kRowsForBigPanel = 42;      ///< 大きな数字を使うのに要る窓の行数
constexpr int kRowsForMeasurements = 29;  ///< 大きな数字を使わないとき、Measure まで出すのに要る行数

constexpr double kArmThrottle = 0.05;  ///< アームできるスロットルの上限（ファームの既定値）
constexpr double kDutyMax = 0.6;       ///< デューティの上限（ファームの既定値）
constexpr double kBatteryLow = 3.6;    ///< 電圧の警告 [V]（ファームの既定値、仮）

const Color kBright = Color::RGB(230, 230, 240);
const Color kGreen = Color::RGB(48, 209, 88);
const Color kGray = Color::RGB(142, 142, 147);
const Color kOrange = Color::RGB(255, 159, 10);
const Color kRed = Color::RGB(255, 69, 58);
const Color kGroove = Color::RGB(48, 48, 60);  ///< バーの背景の溝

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

/// 右の欄の形。窓の大きさで決まる。
struct PanelStyle {
    int columns = 0;           ///< 右の欄の幅
    bool big = false;          ///< 大きな数字と太いバーを使う
    bool measurements = false; ///< 一番下に Measure を出す
};

PanelStyle choose_panel_style(const ScreenState& state) {
    const int left = kLeftMargin + state.image.columns + kPanelGap;
    PanelStyle style;
    style.columns = std::clamp(state.terminal.columns - left - kRightMargin, kMinPanelColumns, kMaxPanelColumns);
    style.big = state.terminal.rows >= kRowsForBigPanel;
    style.measurements = state.terminal.rows >= kRowsForMeasurements;
    return style;
}

/// 割合（0〜1）の横のバー。1文字を8つに分けた記号でなめらかに伸びる。幅は、空いているところいっぱい。
Element bar(double ratio, const Color& fill, int rows) {
    return ftxui::gauge(static_cast<float>(ratio)) | color(fill) | ftxui::bgcolor(kGroove) |
           ftxui::size(ftxui::HEIGHT, ftxui::EQUAL, rows);
}

/// 見出しと数字。big なら、見出しの下に大きな数字を出す。note は見出しの右に添える（無ければ空）。
Element readout(const std::string& title, const std::string& number, const Color& number_color, const Element& note,
                bool big) {
    if (!big) return hbox({heading(title), text("  " + number) | ftxui::bold | color(number_color), text("  "), note});
    std::vector<Element> lines = {hbox({heading(title), text("  "), note})};
    for (const std::string& line : big_text(number)) lines.push_back(text(line) | color(number_color));
    return vbox(lines);
}

/// スロットル。印は、アームできる上限（これ以下でないとアームできない）。上限を超えると緑になる。
Element throttle(const FlightData& flight, const PanelStyle& style) {
    const Color fill = flight.throttle > kArmThrottle ? kGreen : kGray;
    const int mark_column = static_cast<int>(kArmThrottle * style.columns);
    return vbox({
        readout("Throttle", std::format("{:3.0f}%", flight.throttle * 100), kBright, text(""), style.big),
        dim_text(std::string(static_cast<std::size_t>(mark_column), ' ') +
                 std::format("▼ arm limit {:.0f}%", kArmThrottle * 100)),
        bar(flight.throttle, fill, style.big ? 2 : 1),
    });
}

/// モーターのデューティ。上限の 0.6 で満杯。上限に届いたら赤にする。
Element motors(const FlightData& flight, const PanelStyle& style) {
    std::vector<Element> lines = {hbox({heading("Motors"), dim_text("  duty, full = 0.60")})};
    for (std::size_t i = 0; i < flight.duty.size(); ++i) {
        const double duty = flight.duty[i];
        lines.push_back(hbox({
            label(std::format("M{} ", i + 1)),
            bar(duty / kDutyMax, duty >= kDutyMax - 0.01 ? kRed : kGreen, 1) | ftxui::flex,
            value(std::format(" {:.2f}", duty)),
        }));
        if (style.big && i + 1 < flight.duty.size()) lines.push_back(text(""));
    }
    return vbox(lines);
}

Element battery(const FlightData& flight, bool big) {
    const bool low = flight.battery_v < kBatteryLow;
    const Element note = low ? text("電圧が低い") | color(kOrange) : text("");
    return readout("Battery", std::format("{:.2f}{}V", flight.battery_v, big ? "" : " "), low ? kOrange : kBright,
                   note, big);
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
    const Element area = text("") | ftxui::size(ftxui::WIDTH, ftxui::EQUAL, size.columns) |
                         ftxui::size(ftxui::HEIGHT, ftxui::EQUAL, size.rows) | ftxui::reflect(box);
    return vbox({area, ftxui::filler()});  // 右の欄のほうが高いときに、絵の場所が縦に伸びないようにする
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
    size.columns = std::clamp(terminal.columns - kLeftMargin - kPanelGap - kMinPanelColumns - kRightMargin, 16, 44);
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
    const PanelStyle style = choose_panel_style(state);
    std::vector<Element> panel = {
        throttle(state.flight, style), text(""), motors(state.flight, style), text(""), battery(state.flight, style.big),
    };
    if (style.measurements) {
        panel.push_back(text(""));
        panel.push_back(measurements(state, stats));
    }
    const std::string pause = state.paused ? "resume" : "pause";
    const Element keys = state.too_small ? warning("ウィンドウが小さくて計器を出せません")
                                         : dim_text("Ctrl+C: quit | +/-: fps | space: " + pause);
    const Element content = vbox({
        text(""),
        logo(),
        dim_text("Instruments in the terminal · C++ prototype · dummy data"),
        text(""),
        hbox({text("▶ [1] Flight") | ftxui::bold | color(Color::Palette256(135)), dim_text("   [2] Params   [3] Settings")}),
        text(""),
        heading("Attitude"),
        text(""),
        hbox({image_area(state.image, image_box), text(std::string(kPanelGap, ' ')),
              vbox(panel) | ftxui::size(ftxui::WIDTH, ftxui::EQUAL, style.columns)}),
        ftxui::filler(),
        keys,
    });
    return hbox({text(std::string(kLeftMargin, ' ')), content | ftxui::flex});
}
