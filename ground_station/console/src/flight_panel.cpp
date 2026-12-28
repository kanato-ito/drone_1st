#include "flight_panel.hpp"

#include <algorithm>
#include <cmath>
#include <format>

#include "big_text.hpp"
#include "fade.hpp"
#include "theme.hpp"

using ftxui::Color;
using ftxui::Element;
using ftxui::hbox;
using ftxui::text;
using ftxui::vbox;
using namespace theme;

namespace {

/// 割合（0〜1）の横のバー。1文字を8つに分けた記号でなめらかに伸びる。
/// grown は、起動画面から切り替わる間に溝が伸びた割合（ふだんは 1）。
Element bar(double ratio, const Color& fill, int columns, int rows, double grown) {
    return ftxui::gauge(static_cast<float>(ratio)) | ftxui::color(fill) | ftxui::bgcolor(kGroove) |
           ftxui::size(ftxui::HEIGHT, ftxui::EQUAL, rows) |
           ftxui::size(ftxui::WIDTH, ftxui::EQUAL, static_cast<int>(std::lround(columns * grown)));
}

/// 見出しと数字。big なら、見出しの下に大きな数字を出す。note は見出しの右に添える（無ければ空）。
Element readout(const std::string& title, const std::string& number, const Color& number_color, const Element& note,
                bool big) {
    if (!big) return hbox({heading(title), colored("  " + number, number_color) | ftxui::bold, text("  "), note});
    std::vector<Element> lines = {hbox({heading(title), text("  "), note})};
    for (const std::string& line : big_text(number)) lines.push_back(colored(line, number_color));
    return vbox(lines);
}

/// 値が無いときの印
std::string missing(bool big) { return big ? "---" : "—"; }

/// スロットル。印は、アームできる上限（これ以下でないとアームできない）。上限を超えると緑になる。
Element throttle(const FlightView& view, const Layout& layout, double grown) {
    const double limit = view.limits.arm_throttle;
    const double ratio = view.throttle.value_or(0);
    const std::string number = view.throttle ? std::format("{:3.0f}%", ratio * 100) : missing(layout.big_panel);
    const auto mark_column = static_cast<std::size_t>(std::clamp(limit, 0.0, 1.0) * layout.panel_columns);
    return vbox({
        readout("Throttle", number, view.throttle ? kBright : kGray, text(""), layout.big_panel),
        dim_text(std::string(mark_column, ' ') + std::format("▼ arm limit {:.0f}%", limit * 100)),
        hbox({bar(ratio, ratio > limit ? kGreen : kGray, layout.panel_columns, layout.big_panel ? 2 : 1, grown)}),
    });
}

/// モーターのデューティ。上限で満杯。上限に届いたら赤にする。
Element motors(const FlightView& view, const Layout& layout, double grown) {
    constexpr int kNameColumns = 3, kValueColumns = 5;
    const int bar_columns = layout.panel_columns - kNameColumns - kValueColumns;
    const double full = view.limits.duty_max;
    std::vector<Element> lines = {hbox({heading("Motors"), dim_text(std::format("  duty, full = {:.2f}", full))})};
    for (std::size_t i = 0; i < 4; ++i) {
        const double duty = view.telemetry ? view.telemetry->duty[i] : 0;
        lines.push_back(hbox({
            label(std::format("M{} ", i + 1)),
            bar(duty / full, duty >= full - 0.01 ? kRed : kGreen, bar_columns, 1, grown),
            ftxui::filler(),
            value(view.telemetry ? std::format(" {:.2f}", duty) : "    —"),
        }));
        if (layout.big_panel && i + 1 < 4) lines.push_back(text(""));
    }
    return vbox(lines);
}

Element battery(const FlightView& view, const Layout& layout) {
    if (!view.telemetry) return readout("Battery", missing(layout.big_panel), kGray, text(""), layout.big_panel);
    const double volts = view.telemetry->battery_v;
    const bool low = volts < view.limits.battery_low_v;
    const Element note = low ? colored("電圧が低い", kOrange) : text("");
    return readout("Battery", std::format("{:.2f}{}V", volts, layout.big_panel ? "" : " "), low ? kOrange : kBright,
                   note, layout.big_panel);
}

}  // namespace

Element flight_panel(const FlightView& view, const Layout& layout, const Reveal& reveal) {
    return vbox({throttle(view, layout, reveal.first) | faded(reveal.first), text(""),
                 motors(view, layout, reveal.second) | faded(reveal.second), text(""),
                 battery(view, layout) | faded(reveal.third)}) |
           ftxui::size(ftxui::WIDTH, ftxui::EQUAL, layout.panel_columns);
}
