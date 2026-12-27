#include "screen.hpp"

#include "boot_screen.hpp"
#include "details.hpp"
#include "fade.hpp"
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

// ---- どの画面でも上に出す行 ----

Element tab(const std::string& name, bool selected) {
    return selected ? colored(name, kHeading) | ftxui::bold : dim_text(name);
}

/// 1行目：名前、記録、画面の切り替え
Element title_row(const ScreenState& state, const Reveal& reveal) {
    return hbox({
        hbox({heading("drone"), text("  "), toned(state.view.recording) | ftxui::bold}) | faded(reveal.head),
        filler(),
        hbox({tab("[1] Flight", state.page == Page::flight), text("  "),
              tab("[2] Params", state.page == Page::params), text("  "),
              tab("[3] Settings", state.page == Page::settings)}) |
            faded(reveal.first),
    });
}

/// 2行目：機体の状態と表示灯
Element lights_row(const FlightView& view) {
    std::vector<Element> items = {toned(view.drone_state) | ftxui::bold |
                                  ftxui::size(ftxui::WIDTH, ftxui::EQUAL, kStateColumns)};
    for (const TonedText& light : view.lights) {
        const bool lit = light.tone != Tone::dim;
        items.push_back(toned(light) | (lit ? ftxui::bold : ftxui::nothing));
        items.push_back(text(kLightGap));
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

Element flight_page(const ScreenState& state, const LinkState& link, const ImageCounts& images,
                    const Reveal& reveal, ftxui::Box& image_box) {
    std::vector<Element> parts;
    if (state.layout.instruments) {
        parts = {heading("Attitude") | faded(reveal.marks), text(""),
                 hbox({image_area(state.layout.image, image_box), text(std::string(kPanelGap, ' ')),
                       flight_panel(state.view, state.layout, reveal)})};
    }
    if (state.details) {
        if (!parts.empty()) parts.push_back(text(""));
        parts.push_back(details(link, state.view, images));
    }
    return vbox(parts);
}

Element page(const ScreenState& state, const LinkState& link, const ImageCounts& images, const Reveal& reveal,
             ftxui::Box& image_box) {
    switch (state.page) {
        case Page::flight: return flight_page(state, link, images, reveal, image_box);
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
    if (state.boot.showing() && !state.boot.switching()) return dim_text(kBootKeys);
    if (state.page_takes_all_keys() || !state.boot.frame().usual_keys) return dim_text("Ctrl+C: quit");
    const std::string details = state.page == Page::flight ? "d: details | " : "";
    return dim_text("1/2/3: screen | r: record | c: clear estop | " + details + "Ctrl+C: quit");
}

}  // namespace

bool ScreenState::on_boot_key(const ftxui::Event& event) {
    if (!boot.showing()) return false;
    if (event == ftxui::Event::Return || event == ftxui::Event::Character('1')) {
        boot.leave();
    } else if (event == ftxui::Event::Character('2')) {
        boot.leave();
        page = Page::params;
    } else if (event == ftxui::Event::Character('3')) {
        boot.leave();
        page = Page::settings;
    }
    return true;
}

std::vector<LinkRequest> ScreenState::on_pad(PadAction action, const LinkState& link, double now_ms) {
    if (boot.showing()) {
        if (action == PadAction::next_page) boot.leave();
        return {};
    }
    if (action != PadAction::next_page) {
        if (page == Page::params) return params.on_pad(action, link, now_ms);
    } else if (!page_takes_all_keys()) {
        page = page == Page::flight ? Page::params : page == Page::params ? Page::settings : Page::flight;
    }
    return {};
}

namespace {

/// 左右に余白を付ける。
Element with_margins(const Element& content) {
    return hbox({text(std::string(kLeftMargin, ' ')), content | ftxui::flex, text(std::string(kRightMargin, ' '))});
}

/// ふだんの画面。reveal は、起動画面から切り替わる間の濃さ。
Element usual_screen(const ScreenState& state, const LinkState& link, const ImageCounts& images, const Reveal& reveal,
                     ftxui::Box& image_box) {
    std::vector<Element> rows = {
        title_row(state, reveal),
        lights_row(state.view) | faded(reveal.head),
        alert_rows(state.view, state.layout.text_columns) | faded(reveal.head),
        text(""),
        page(state, link, images, reveal, image_box) | ftxui::flex,
    };
    if (state.page != Page::flight) rows.push_back(page_keys(state, link));
    rows.push_back(bottom_row(state));
    return with_margins(vbox(rows));
}

}  // namespace

Element build_screen(const ScreenState& state, const LinkState& link, const ImageCounts& images,
                     ftxui::Box& image_box) {
    const BootFrame frame = state.boot.frame();
    if (!state.boot.showing()) return usual_screen(state, link, images, frame.reveal, image_box);

    const Element boot = boot_text(state.boot.preflight(), state.view, state.boot_layout);
    if (!state.boot.switching()) return with_margins(vbox({boot, filler(), bottom_row(state)}));
    // 切り替わりの間は、ふだんの画面の上に、消えていく起動中の文字を重ねる
    const Element below = usual_screen(state, link, images, frame.reveal, image_box);
    if (frame.log <= 0) return below;
    return ftxui::dbox({below, with_margins(vbox({boot | faded(frame.log), filler()}))});
}
