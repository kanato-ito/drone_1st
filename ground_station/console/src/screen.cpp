#include "screen.hpp"

#include "details.hpp"
#include "flight_panel.hpp"
#include "param_screen.hpp"
#include "settings_screen.hpp"
#include "theme.hpp"

using ftxui::Color;
using ftxui::Element;
using ftxui::filler;
using ftxui::hbox;
using ftxui::text;
using ftxui::vbox;
using namespace theme;

namespace {

/// 青→紫→桃色のロゴ
Element logo() {
    const auto gradient = ftxui::LinearGradient()
                              .Angle(0)
                              .Stop(Color::RGB(66, 133, 244), 0.0F)
                              .Stop(Color::RGB(168, 85, 247), 0.33F)
                              .Stop(Color::RGB(217, 70, 239), 0.67F)
                              .Stop(Color::RGB(219, 60, 140), 1.0F);
    return vbox({
               text("█▀▄ █▀▄ █▀█ █▄ █ █▀▀"),
               text("█ █ █▀▄ █ █ █ ▀█ █▀▀"),
               text("▀▀  ▀ ▀ ▀▀▀ ▀  ▀ ▀▀▀"),
           }) |
           ftxui::color(gradient);
}

// ---- どの画面でも上に出す行 ----

Element tab(const std::string& name, bool selected) {
    return selected ? colored(name, Color::Palette256(135)) | ftxui::bold : dim_text(name);
}

/// 1行目：名前、記録、画面の切り替え
Element title_row(const ScreenState& state) {
    return hbox({
        heading("drone"),
        text("  "),
        toned(state.view.recording) | ftxui::bold,
        filler(),
        tab("[1] Flight", state.page == Page::flight),
        text("  "),
        tab("[2] Params", state.page == Page::params),
        text("  "),
        tab("[3] Settings", state.page == Page::settings),
    });
}

/// 2行目：機体の状態と表示灯
Element lights_row(const FlightView& view) {
    std::vector<Element> items = {toned(view.drone_state) | ftxui::bold |
                                  ftxui::size(ftxui::WIDTH, ftxui::EQUAL, 11)};
    for (const TonedText& light : view.lights) {
        const bool lit = light.tone != Tone::dim;
        items.push_back(toned(light) | (lit ? ftxui::bold : ftxui::nothing));
        items.push_back(text("   "));
    }
    return hbox(items);
}

/// 3〜4行目：理由と警告。非常停止なら、行全体を赤くする。
Element alert_rows(const FlightView& view, int columns) {
    std::vector<Element> rows;
    for (const auto& line : pack_alerts(view.alerts, columns, kAlertRows)) {
        std::vector<Element> items;
        for (const TonedText& alert : line) {
            items.push_back(view.estop ? colored(alert.text, Color::White) : toned(alert));
        }
        rows.push_back(hbox(items) | ftxui::bold);
    }
    while (rows.size() < kAlertRows) rows.push_back(text(""));
    const Element all = vbox(rows);
    return view.estop ? all | ftxui::bgcolor(kEstopRed) : all;
}

// ---- 画面ごとの中身 ----

/// 絵のための空き地
Element image_area(const ImageSize& size, ftxui::Box& box) {
    const Element area = text("") | ftxui::size(ftxui::WIDTH, ftxui::EQUAL, size.columns) |
                         ftxui::size(ftxui::HEIGHT, ftxui::EQUAL, size.rows) | ftxui::reflect(box);
    return vbox({area, filler()});  // 右の欄のほうが高いときに、絵の場所が縦に伸びないようにする
}

Element flight_page(const ScreenState& state, const LinkState& link, const ImageCounts& images, ftxui::Box& image_box) {
    std::vector<Element> parts;
    if (state.layout.instruments) {
        parts = {heading("Attitude"), text(""),
                 hbox({image_area(state.layout.image, image_box), text(std::string(kPanelGap, ' ')),
                       flight_panel(state.view, state.layout)})};
    }
    if (state.details) {
        if (!parts.empty()) parts.push_back(text(""));
        parts.push_back(details(link, state.view, images));
    }
    return vbox(parts);
}

Element page(const ScreenState& state, const LinkState& link, const ImageCounts& images, ftxui::Box& image_box) {
    switch (state.page) {
        case Page::flight: return flight_page(state, link, images, image_box);
        case Page::params: return param_screen(state.params, link);
        case Page::settings: return settings_screen(state.settings, link, state.drone_host);
    }
    return text("");
}

/// 今の画面だけで使うキー
Element page_keys(const ScreenState& state, const LinkState& link) {
    return dim_text(state.page == Page::params ? param_keys(state.params, link) : settings_keys(state.settings));
}

/// 一番下の行：終わるかの確認、窓が小さいときの知らせ、ふだんはどの画面でも使えるキー
Element bottom_row(const ScreenState& state) {
    if (state.asking_quit) {
        return colored(" 飛行中です。終わると機体は降下します。もう一度 Ctrl+C で終わります ", Color::Black) |
               ftxui::bgcolor(kOrange) | ftxui::bold;
    }
    if (state.too_small) return colored("ウィンドウが小さくて計器を出せません", kRed);
    if (state.page_takes_all_keys()) return dim_text("Ctrl+C: quit");
    const std::string details = state.page == Page::flight ? "d: details | " : "";
    return dim_text("1/2/3: screen | r: record | c: clear estop | " + details + "Ctrl+C: quit");
}

}  // namespace

std::vector<LinkRequest> ScreenState::on_pad(PadAction action, const LinkState& link, double now_ms) {
    if (action != PadAction::next_page) {
        if (page == Page::params) return params.on_pad(action, link, now_ms);
    } else if (!page_takes_all_keys()) {
        page = page == Page::flight ? Page::params : page == Page::params ? Page::settings : Page::flight;
    }
    return {};
}

Element build_screen(const ScreenState& state, const LinkState& link, const ImageCounts& images,
                     ftxui::Box& image_box) {
    if (state.splash) return logo() | ftxui::center;
    std::vector<Element> rows = {
        title_row(state),
        lights_row(state.view),
        alert_rows(state.view, state.layout.text_columns),
        text(""),
        page(state, link, images, image_box) | ftxui::flex,
    };
    if (state.page != Page::flight) rows.push_back(page_keys(state, link));
    rows.push_back(bottom_row(state));
    const Element content = vbox(rows);
    return hbox({text(std::string(kLeftMargin, ' ')), content | ftxui::flex, text(std::string(kRightMargin, ' '))});
}
