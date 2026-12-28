#include "boot_screen.hpp"

#include <array>
#include <format>

#include "theme.hpp"

using ftxui::Element;
using ftxui::hbox;
using ftxui::text;
using ftxui::vbox;
using namespace theme;

namespace {

constexpr int kNameColumns = 11;  ///< 点検の項目名の幅

Element fixed(const Element& element, int columns) {
    return element | ftxui::size(ftxui::WIDTH, ftxui::EQUAL, columns);
}

Element blank_rows(int rows) { return text("") | ftxui::size(ftxui::HEIGHT, ftxui::EQUAL, rows); }

/// 状態の行の表示灯。点検が済むまでは "LINK --"、済んだら Flight の画面と同じ値。
struct Light {
    CheckId check;
    const char* pending;
    int columns;  ///< 値が入ったときの幅。済む前と後で、右の文字が動かないようにする
};
constexpr std::array kLights = {
    Light{CheckId::drone, "LINK --", 7},
    Light{CheckId::gamepad, "PAD --", 6},
    Light{CheckId::motors, "MOTORS --", 10},
    Light{CheckId::standby, "CTRL --", 8},
    Light{CheckId::standby, "SAT", 3},  // 値は無い。最後の項目が済んだら色だけ変える
};

Element state_row(const Preflight& preflight, const FlightView& view) {
    std::vector<Element> items = {
        fixed(colored(preflight.all_passed() ? "STANDBY" : "BOOTING", kBright) | ftxui::bold, kStateColumns)};
    for (std::size_t i = 0; i < kLights.size(); ++i) {
        const Light& light = kLights[i];
        const bool passed = preflight.passed(light.check);
        const Element shown = passed ? colored(view.lights[i].text, kGray) : dim_text(light.pending);
        items.push_back(shown | ftxui::size(ftxui::WIDTH, ftxui::GREATER_THAN, light.columns));
        items.push_back(text(kLightGap));
    }
    return hbox(items);
}

/// 点検ログの1行。"[ok] gamepad    Xbox Wireless Controller"
Element check_row(const CheckLine& line) {
    struct Look {
        const char* mark;
        ftxui::Color mark_color, text_color, result_color;
    };
    const auto look = [&line]() -> Look {
        switch (line.state) {
            case CheckLine::State::waiting: return {"--", kDim, kDim, kDim};
            case CheckLine::State::checking: return {"..", kHeading, kBright, kBright};
            case CheckLine::State::passed: return {"ok", kPassed, kGray, kGray};
            case CheckLine::State::caution: return {"!!", kOrange, kGray, kOrange};
        }
        return {"--", kDim, kDim, kDim};
    }();
    const Element row = hbox({
        colored("[", look.text_color),
        colored(look.mark, look.mark_color),
        colored("] ", look.text_color),
        fixed(colored(line.name, look.text_color), kNameColumns),
        colored(line.result, look.result_color),
        colored(line.reason.empty() ? "" : "  " + line.reason, kOrange) | ftxui::xflex_shrink,  // 長ければ切る
    });
    return line.state == CheckLine::State::checking ? row | ftxui::bold : row;
}

}  // namespace

Element boot_text(const Preflight& preflight, const FlightView& view, const BootLayout& layout) {
    std::vector<Element> rows = {
        blank_rows(layout.state_row),
        state_row(preflight, view),
        blank_rows(layout.gap_below_state),
        hbox({fixed(colored("Preflight", kGray), kStateColumns),
              colored(std::format("{}/{}", preflight.passed_count(), Preflight::total()), kGray)}),
        colored(preflight.headline(), kBright) | ftxui::bold,
        blank_rows(layout.gap_above_checks),
    };
    for (const CheckLine& line : preflight.lines()) rows.push_back(check_row(line));
    return vbox(rows);
}
