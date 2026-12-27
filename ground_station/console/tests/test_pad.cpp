// コントローラーでの画面の操作の試験
#include <unistd.h>

#include <filesystem>
#include <fstream>

#include "check.hpp"
#include "pad_input.hpp"
#include "screen.hpp"

namespace {

namespace fs = std::filesystem;
using ftxui::Event;
using Actions = std::vector<PadAction>;
using enum PadAction;

/// 1コマずつ進めるコントローラー
struct Pad {
    PadInput input;
    ScreenButtons buttons;
    std::uint32_t connection = 0;
    double now = 0;

    Pad() { frame(); }  // つながって、何も押していないところから始める
    Actions frame(double ms = 33) { return input.update(PadState{buttons, connection}, now += ms); }
    Actions lost() { return input.update(std::nullopt, now += 33); }
    /// 離して、次の操作に備える
    void release() {
        buttons = {};
        frame();
    }
    /// 押したまま ms の間 10ms ごとに進め、出た操作の数を返す
    std::size_t hold(double ms) {
        std::size_t n = 0;
        for (double t = 0; t < ms; t += 10) n += frame(10).size();
        return n;
    }
};

void test_press() {
    Pad p;
    const auto once = [&](auto change, PadAction action, const std::string& name) {
        change(p.buttons);
        const bool first = p.frame() == Actions{action};
        const bool then = p.frame().empty();
        p.release();
        check(first && then, name + "：押した瞬間に1回");
    };
    once([](ScreenButtons& b) { b.right_shoulder = true; }, next_page, "RB");
    once([](ScreenButtons& b) { b.dpad_up = true; }, up, "十字キー上");
    once([](ScreenButtons& b) { b.dpad_down = true; }, down, "十字キー下");
    once([](ScreenButtons& b) { b.dpad_left = true; }, left, "十字キー左");
    once([](ScreenButtons& b) { b.dpad_right = true; }, right, "十字キー右");
    once([](ScreenButtons& b) { b.left_trigger = 1; }, decrease, "LT");
    once([](ScreenButtons& b) { b.right_trigger = 1; }, increase, "RT");
}

void test_repeat() {
    Pad p;
    p.buttons.right_trigger = 1;
    check(p.hold(400) == 1 && p.hold(20) == 1, "押し続けると、0.4 秒後にくり返し始める");
    check(p.hold(1000) == 10, "くり返しは 0.1 秒ごと");
    p.release();
    p.buttons.dpad_down = true;
    check(p.hold(1000) > 5, "十字キーもくり返す");
    p.release();
    p.buttons.right_shoulder = true;
    check(p.hold(2000) == 1, "RB はくり返さない");
}

void test_trigger_threshold() {
    Pad p;
    const auto pull = [&](double value) {
        p.buttons.right_trigger = value;
        return p.frame().size();
    };
    check(pull(0.5) == 0 && pull(0.51) == 1, "トリガーは 0.5 を超えたら押した");
    check(pull(0.4) == 0 && pull(0.6) == 0 && pull(0.3) == 0 && pull(0.6) == 0, "境目で揺れても、押し直しにならない");
    check(pull(0.29) == 0 && pull(0.6) == 1, "0.3 を下回ったら離した");
}

void test_together() {
    Pad p;
    p.buttons.dpad_right = true;
    p.frame();
    p.buttons.dpad_up = true;
    check(p.frame().empty() && p.frame(500) == Actions{right}, "斜めでは、先に押した方向を続ける");
    p.buttons.dpad_right = false;
    check(p.hold(1000) == 0, "あとから触れた方向は、離すまで効かない");
    p.release();
    p.buttons.dpad_up = p.buttons.dpad_left = true;
    check(p.frame().size() == 1, "同時に押しても1方向だけ");
    p.release();
    p.buttons.left_trigger = p.buttons.right_trigger = 1;
    check(p.hold(1000) == 0, "LT と RT を同時に押したら何もしない");
    p.buttons.left_trigger = 0;
    check(p.hold(1000) == 0, "片方を離しただけでは動き出さない");
    p.release();
    p.buttons.right_trigger = 1;
    check(p.frame().size() == 1, "両方離せば、また効く");
    p.buttons.right_shoulder = true;
    check(p.frame(500) == Actions{next_page} && p.hold(1000) == 0, "画面を切り替えたら、押したままの RT は止まる");
}

void test_interrupted() {
    PadInput fresh;
    ScreenButtons held;
    held.right_trigger = 1;
    held.right_shoulder = true;
    check(fresh.update(PadState{held, 0}, 0).empty() && fresh.update(PadState{held, 0}, 1000).empty(),
          "起動したときに押されていたボタンは、離すまで効かない");
    Pad p;
    p.buttons.right_trigger = 1;
    p.frame();
    check(p.lost().empty() && p.hold(1000) == 0, "途切れたらくり返しを止め、戻っても離すまで効かない");
    p.release();
    p.buttons.right_trigger = 1;
    check(p.frame().size() == 1, "離せば、また効く");
    ++p.connection;
    check(p.hold(1000) == 0, "つなぎ直した直後も、離すまで効かない");

    LinkState link = state_from("status_flight");
    check(pad_state(link).has_value(), "つながっていれば、コントローラーを読む");
    link.status_age_s = 0.2;
    check(!pad_state(link), "知らせが古ければ読まない");
    link.status_age_s = 0;
    link.status->controller_connected = false;
    check(!pad_state(link) && !pad_state(LinkState{}), "コントローラーが無ければ読まない");
}

LinkState standby_link() {
    LinkState link = state_from("status_flight");
    link.status->drone.latest->state = static_cast<std::uint8_t>(DroneState::standby);
    link.params = ParamStatus{};
    link.params->connection = ParamConnection::connected;
    link.params->host = link.status->drone.host;
    for (const ParamDef& d : all_params()) link.params->entries[d.id].value = d.default_value;
    link.params_age_s = 0;
    return link;
}

void test_pages() {
    const LinkState link = standby_link();
    ScreenState s;
    const auto next = [&] {
        s.on_pad(next_page, link);
        return s.page;
    };
    check(next() == Page::params && next() == Page::settings && next() == Page::flight, "RB で画面を順に切り替える");
    for (const PadAction a : {up, down, left, right, decrease, increase}) s.on_pad(a, link);
    s.page = Page::settings;
    for (const PadAction a : {up, down, left, right, decrease, increase}) s.on_pad(a, link);
    check(s.params.selected().id == 1 && s.params.edits().changes(link.params->entries).empty() && !s.settings.editing(),
          "Flight と Settings では、RB だけが効く");
    s.settings.on_key(Event::Return, link, "127.0.0.1");
    check(s.settings.editing() && next() == Page::settings && s.settings.input().text() == "127.0.0.1",
          "IP の入力中は、RB も効かない");
}

void test_params_page() {
    LinkState link = standby_link();
    ScreenState s;
    s.page = Page::params;
    const auto text = [&](std::uint16_t id) { return s.params.edits().text(*find_param(id), link.params->entries); };
    s.on_pad(right, link);
    s.on_pad(down, link);
    check(s.params.selected().id == 8, "十字キーで欄を選ぶ");
    s.on_pad(left, link);
    s.on_pad(left, link);
    check(s.params.selected().id == 32, "行をまたぐのも、矢印キーと同じ");
    s.on_pad(increase, link);
    const std::string more = text(32);
    s.on_pad(decrease, link);
    check(more == "0.55" && text(32) == "0.5", "RT / LT で刻みずつ増減する");
    link.status->drone.latest->state = 3;
    s.on_pad(increase, link);
    check(text(32) == "0.5" && s.params.notice().text.find("変更できません") != std::string::npos,
          "STANDBY でなければ変わらず、理由が出る");
}

/// どの場面でも、コントローラーだけでは送信・上書き・読み込みが起きない。
void test_no_risky_path(const fs::path& folder) {
    const LinkState link = standby_link();
    const auto page_in = [&](const std::string& keys) {
        ScreenState s;
        s.page = Page::params;
        s.params = ParamPage(folder);
        for (const char c : keys) s.params.on_key(c == '\n' ? Event::Return : Event::Character(c), link, 0);
        return s;
    };
    const auto press_all = [&](ScreenState& s) {
        for (int i = 0; i < 3; ++i) {
            for (const PadAction a : {next_page, up, left, right, decrease, increase, down}) s.on_pad(a, link);
        }
    };
    using Mode = ParamPage::Mode;
    const auto stays = [&](const std::string& keys, Mode mode, const std::string& name) {
        ScreenState s = page_in(keys);
        const std::string input = s.params.input().text();
        const auto changes = s.params.edits().changes(link.params->entries).size();
        const bool started = s.params.mode() == mode;
        press_all(s);
        check(started && s.params.mode() == mode && s.page == Page::params && s.params.input().text() == input &&
                  s.params.edits().changes(link.params->entries).size() == changes,
              name + "：コントローラーでは何も決まらない");
        return s;
    };
    stays("\n5", Mode::input, "値の入力中");
    stays("w", Mode::save_name, "保存名の入力中");
    page_in("+wx\n");
    page_in("+wy\n");
    const auto written = fs::last_write_time(folder / "x.json");
    stays("wx\n", Mode::overwrite, "上書きの確認中");
    check(fs::last_write_time(folder / "x.json") == written, "上書きもされない");
    check(stays("+s", Mode::confirm, "送る前の確認").params.confirming().size() == 1, "確認の中身も変わらない");
    ScreenState choose = stays("o", Mode::choose_set, "組の一覧");
    check(choose.params.list_row() == 1, "一覧では、十字キーの下で行を送る");
    choose.on_pad(up, link);
    check(choose.params.list_row() == 0, "一覧では、十字キーの上で行を戻す");
}

}  // namespace

void test_pad() {
    test_press();
    test_repeat();
    test_trigger_threshold();
    test_together();
    test_interrupted();
    test_pages();
    test_params_page();
    const fs::path folder = fs::temp_directory_path() / ("drone_console_pad_" + std::to_string(getpid()));
    test_no_risky_path(folder);
    fs::remove_all(folder);
}
