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
    once([](ScreenButtons& b) { b.a = true; }, submit, "A");
    once([](ScreenButtons& b) { b.x = true; }, cancel, "X");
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
    p.release();
    p.buttons.a = true;
    check(p.hold(2000) == 1, "A は押したままでもくり返さない（押し直しが要る）");
    p.release();
    p.buttons.x = true;
    check(p.hold(2000) == 1, "X はくり返さない");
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
    held.right_shoulder = held.a = true;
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
    for (const Page page : {Page::flight, Page::params, Page::settings}) {
        s.page = page;
        check(s.uses_a_button() == (page == Page::params), "A を画面で使うのは Params だけ");
    }
    s.page = Page::flight;
    const auto next = [&] {
        s.on_pad(next_page, link, 0);
        return s.page;
    };
    check(next() == Page::params && next() == Page::settings && next() == Page::flight, "RB で画面を順に切り替える");
    for (const PadAction a : {up, down, left, right, decrease, increase, submit, cancel}) s.on_pad(a, link, 0);
    s.page = Page::settings;
    for (const PadAction a : {up, down, left, right, decrease, increase, submit, cancel}) s.on_pad(a, link, 0);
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
    s.on_pad(right, link, 0);
    s.on_pad(down, link, 0);
    check(s.params.selected().id == 8, "十字キーで欄を選ぶ");
    s.on_pad(left, link, 0);
    s.on_pad(left, link, 0);
    check(s.params.selected().id == 32, "行をまたぐのも、矢印キーと同じ");
    s.on_pad(increase, link, 0);
    const std::string more = text(32);
    s.on_pad(decrease, link, 0);
    check(more == "0.55" && text(32) == "0.5", "RT / LT で刻みずつ増減する");
    link.status->drone.latest->state = 3;
    s.on_pad(increase, link, 0);
    check(text(32) == "0.5" && s.params.notice().text.find("変更できません") != std::string::npos,
          "STANDBY でなければ変わらず、理由が出る");
}

/// Params で値を1つ変え、確認を 1000ms に出したところ
struct Sending {
    LinkState link = standby_link();
    ScreenState s;

    explicit Sending(bool by_keyboard = false) {
        s.page = Page::params;
        s.on_pad(increase, link, 0);
        if (by_keyboard) {
            s.params.on_key(Event::Character('s'), link, 0);
        } else {
            s.on_pad(submit, link, 1000);
        }
        s.params.update(link, true, 1000);
    }
    bool confirming() const { return s.params.mode() == ParamPage::Mode::confirm; }
    std::vector<LinkRequest> press_a(double now_ms) { return s.on_pad(submit, link, now_ms); }
};

void test_send() {
    for (const bool by_keyboard : {false, true}) {
        const std::string opened = by_keyboard ? "s で出した確認：" : "A で出した確認：";
        Sending t(by_keyboard);
        check(t.confirming() && t.press_a(1499).empty() && t.confirming(), opened + "0.5 秒以内の A は無視する");
        const auto sent = t.press_a(1500);
        const auto* write = sent.size() == 1 ? std::get_if<request::WriteParams>(&sent[0]) : nullptr;
        check(write && write->writes.size() == 1 && write->writes[0].id == 1 && write->writes[0].value == 4.1F && !t.confirming(),
              opened + "もう一度 A で、確認した値だけを送る");
        check(t.press_a(3000).empty(), opened + "送ったあとの A では、重ねて送らない");
    }
    Sending same_frame;
    same_frame.s.on_pad(cancel, same_frame.link, 9000);
    check(!same_frame.confirming() && same_frame.s.params.edits().text(*find_param(1), same_frame.link.params->entries) == "4.1",
          "X は確認をやめる。変えた値は残る");
    check(same_frame.s.on_pad(cancel, same_frame.link, 9000).empty() &&
              same_frame.s.params.edits().text(*find_param(1), same_frame.link.params->entries) == "4.1",
          "確認中でなければ、X は何もしない");
    check(same_frame.press_a(9001).empty() && same_frame.press_a(9002).empty() && same_frame.confirming(),
          "確認を出し直したら、0.5 秒も数え直す");

    // 押しっぱなし：ボタンの読み取りから通しで
    Sending held;
    held.s.on_pad(cancel, held.link, 1000);
    Pad p;
    p.now = 2000;
    p.buttons.a = true;
    std::size_t sent = 0;
    for (int i = 0; i < 100; ++i) {
        for (const PadAction a : p.frame()) sent += held.s.on_pad(a, held.link, p.now).size();
        held.s.params.update(held.link, true, p.now);
    }
    check(sent == 0 && held.confirming(), "A を押しっぱなしにしても、確認が出るだけで送らない");
    p.release();
    p.buttons.a = true;
    for (const PadAction a : p.frame()) sent += held.s.on_pad(a, held.link, p.now).size();
    check(sent == 1, "離して押し直せば送る");
}

void test_send_is_checked_again() {
    for (const DroneState state : {DroneState::wait_comm, DroneState::flight, DroneState::descent, DroneState::estop}) {
        Sending t;
        t.link.status->drone.latest->state = static_cast<std::uint8_t>(state);
        const std::string name = "状態 " + std::to_string(static_cast<int>(state));
        check(t.press_a(5000).empty() && t.s.params.notice().text.find("変更できません") != std::string::npos,
              name + "：確認中に変わったら、A で送らない");
        check(t.press_a(6000).empty() && !t.confirming(), name + "：確認も出さない");
    }
    Sending changed;
    changed.link.params->entries[1].value = 3;
    check(changed.press_a(5000).empty() && changed.s.params.notice().text.find("機体の値が変わりました") != std::string::npos,
          "確認中に機体の値が変わったら、A で送らない");
    Sending lost;
    lost.link.params_age_s = 10;
    check(lost.press_a(5000).empty(), "設定の接続が切れたら、A で送らない");

    Sending invalid;
    invalid.s.on_pad(cancel, invalid.link, 1000);
    invalid.s.params.on_key(Event::Return, invalid.link, 0);
    for (const char c : std::string("-1")) invalid.s.params.on_key(Event::Character(c), invalid.link, 0);
    invalid.s.params.on_key(Event::Return, invalid.link, 0);
    check(invalid.press_a(5000).empty() && !invalid.confirming(), "条件に合わない値があれば、確認を出さない");
    LinkState link = standby_link();
    ScreenState none;
    none.page = Page::params;
    check(none.on_pad(submit, link, 0).empty() && none.params.mode() == ParamPage::Mode::browse, "変更が無ければ、確認を出さない");
    Sending elsewhere;
    elsewhere.s.page = Page::flight;
    check(elsewhere.press_a(5000).empty(), "ほかの画面では、A で送らない");
}

/// 入力中・上書きの確認中・組の一覧では、コントローラーで何も決まらない。
void test_no_risky_path(const fs::path& folder) {
    const LinkState link = standby_link();
    const auto page_in = [&](const std::string& keys) {
        ScreenState s;
        s.page = Page::params;
        s.params = ParamPage(folder);
        for (const char c : keys) s.params.on_key(c == '\n' ? Event::Return : Event::Character(c), link, 0);
        return s;
    };
    std::size_t requests = 0;
    const auto press_all = [&](ScreenState& s) {
        for (int i = 0; i < 3; ++i) {
            for (const PadAction a : {next_page, up, left, right, decrease, increase, submit, cancel, down}) {
                requests += s.on_pad(a, link, 1e6).size();
            }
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
    ScreenState choose = stays("o", Mode::choose_set, "組の一覧");
    check(choose.params.list_row() == 1, "一覧では、十字キーの下で行を送る");
    choose.on_pad(up, link, 0);
    check(choose.params.list_row() == 0, "一覧では、十字キーの上で行を戻す");
    check(requests == 0, "この間、機体へは何も送らない");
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
    test_send();
    test_send_is_checked_again();
    const fs::path folder = fs::temp_directory_path() / ("drone_console_pad_" + std::to_string(getpid()));
    test_no_risky_path(folder);
    fs::remove_all(folder);
}
