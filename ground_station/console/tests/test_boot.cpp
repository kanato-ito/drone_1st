// 起動画面：点検の判断、時間割、抜け方、文字の並び、絵のつながり
#include <cmath>
#include <cstdlib>
#include <format>
#include <vector>

#include "../tools/sample_boot.hpp"
#include "../tools/screen_text.hpp"
#include "boot_painter.hpp"
#include "boot_screen.hpp"
#include "check.hpp"
#include "theme.hpp"

namespace {

using ftxui::Event;
using State = CheckLine::State;

const LinkState& ready() {
    static const LinkState link = ready_link(state_from("status_flight"));
    return link;
}

/// 100ms ごとに進めて、点検がそれ以上進まなくなるところまで動かす。
Preflight run(const LinkState& link, double ms = 5000) {
    Preflight p(0);
    for (double now = 0; now <= ms; now += 100) p.update(link, now);
    return p;
}

void test_each_check() {
    check(run(ready()).all_passed() && run(ready()).headline() == "Ready", "全部そろえば Ready");

    /// 1つだけ条件を崩すと、その項目で止まる
    const auto stops_at = [](CheckId id, const std::string& reason, auto spoil) {
        LinkState link = ready();
        spoil(link);
        const Preflight p = run(link);
        const auto index = static_cast<std::size_t>(id);
        const CheckLine& line = p.lines()[index];
        check(p.passed_count() == index && line.state == State::checking &&
                  line.reason.find(reason) != std::string::npos,
              std::format("{}：条件を満たすまで ok にならず、理由を出す", line.name));
    };
    using enum CheckId;
    stops_at(link_app, "通信係を起動しています", [](LinkState& l) { l.status.reset(); });
    stops_at(link_app, "秒届いていません", [](LinkState& l) { l.status_age_s = 0.5; });
    stops_at(gamepad, "コントローラーがつながっていません", [](LinkState& l) { l.status->controller_connected = false; });
    stops_at(sticks, "スティックが中央に戻っていません", [](LinkState& l) { l.status->sticks.right_y = -0.11; });
    stops_at(estop, "非常停止を送信中", [](LinkState& l) { l.status->estop_latched = true; });
    stops_at(drone, kNoDroneHost, [](LinkState& l) { l.status->drone.host.reset(); });
    stops_at(drone, "機体（192.168.1.50）からログが届いていません", [](LinkState& l) {
        l.status->drone.last_log_age_s.reset();
        l.status->drone.latest.reset();
    });
    stops_at(drone, "機体からのログが 0.3 秒", [](LinkState& l) { l.status->drone.last_log_age_s = 0.3; });
    stops_at(imu, "起動が終わっていません", [](LinkState& l) { l.status->drone.latest->state = 0; });
    stops_at(imu, "", [](LinkState& l) { l.status->drone.latest->state = 5; });
    stops_at(params, "設定をまだ読めていません", [](LinkState& l) { l.params->entries.begin()->second.value.reset(); });
    stops_at(params, "設定をまだ読めていません", [](LinkState& l) { l.params->connection = ParamConnection::connecting; });
    stops_at(motors, "モーターが止まっていません",
             [](LinkState& l) { l.status->drone.latest->flags = log_flag::motors_on; });
    stops_at(standby, "STANDBY になっていません", [](LinkState& l) { l.status->drone.latest->state = 1; });

    LinkState edge = ready();
    edge.status->sticks.left_x = 0.10;
    check(run(edge).all_passed(), "スティックの遊び（0.10）までは中央とみなす");
}

void test_check_values() {
    const auto line = [](const LinkState& link, CheckId id) { return run(link).lines()[static_cast<std::size_t>(id)]; };
    check(line(ready(), CheckId::gamepad).result == "Xbox Wireless Controller", "コントローラーの名前を出す");
    check(line(ready(), CheckId::drone).result == "192.168.1.50", "機体の IP を出す");
    check(line(ready(), CheckId::params).result == std::format("{} values", all_params().size()), "読めた項目の数を出す");
    LinkState low = ready();
    low.status->drone.latest->battery_mv = 100;
    const CheckLine battery = line(low, CheckId::battery);
    check(run(low).all_passed() && battery.state == State::caution && battery.result == "0.10 V" &&
              battery.reason == "電圧が低い",
          "電圧が低くても先へ進み、注意を出す");
    low.status->controller_name.reset();
    check(line(low, CheckId::gamepad).result == "connected", "名前が分からなければ connected");
}

void test_pace() {
    Preflight p(0);
    p.update(ready(), 0);
    check(p.passed_count() == 0 && p.lines()[0].state == State::checking && p.lines()[1].state == State::waiting,
          "始めは1つ目を点検中");
    p.update(ready(), 149);
    const bool early = p.passed_count() == 0;
    p.update(ready(), 150);
    p.update(ready(), 151);
    check(early && p.passed_count() == 1, "1項目進むごとに 150 ms 空ける");
    for (double now = 300; now <= 1050; now += 150) p.update(ready(), now);
    const bool seven = p.passed_count() == 7;
    LinkState lost = ready();
    lost.status->controller_connected = false;
    p.update(lost, 1100);
    check(seven && p.passed_count() == 1 && p.lines()[1].state == State::checking && p.lines()[1].reason.empty(),
          "前の項目の条件が崩れたら、そこまで戻る");
    p.update(lost, 3099);
    const bool quiet = p.lines()[1].reason.empty();
    p.update(lost, 3100);
    check(quiet && p.lines()[1].reason == kNoController, "2秒進まなければ、理由を出す");
}

bool near(double a, double b) { return std::abs(a - b) < 1e-6; }

void test_timeline() {
    const BootFrame booting = boot_frame(-1), start = boot_frame(0.35), end = boot_frame(kBootSwitchSeconds);
    check(booting.log == 1 && booting.logo_shown && booting.logo_height == 1 && booting.open == 0 &&
              booting.reveal.head == 0 && booting.reveal.third == 0,
          "起動中は、ロゴと点検ログだけ");
    check(start.log == 1 && near(boot_frame(0.60).log, 0), "文字は 0.35〜0.60 秒で消える");
    check(near(boot_frame(0.45).logo_move, 0) && near(boot_frame(0.625).logo_move, 0.5) &&
              near(boot_frame(0.80).logo_move, 1),
          "ロゴは 0.45〜0.80 秒で下りる");
    check(near(boot_frame(0.90).logo_height, 0.75) && boot_frame(0.999).logo_shown && !boot_frame(1.0001).logo_shown,
          "ロゴは 0.80〜1.00 秒でつぶれる");
    check(!boot_frame(0.97).line_shown && boot_frame(0.98).line_shown && boot_frame(1.25).line_shown &&
              !boot_frame(1.35).line_shown,
          "線は、ロゴがつぶれてから姿勢計が開き始めるまで出る");
    check(near(boot_frame(0.95).line_shrink, 0) && near(boot_frame(1.20).line_shrink, 1), "線は 0.95〜1.20 秒で縮む");
    check(near(boot_frame(1.20).open, 0) && near(boot_frame(1.40).open, 0.5) && near(boot_frame(1.60).open, 1),
          "姿勢計は 1.20〜1.60 秒で開く");
    check(near(boot_frame(1.65).reveal.marks, 0.5) && near(boot_frame(1.0).reveal.head, 1), "目盛りと上の2行の濃さ");
    check(boot_frame(1.79).usual_keys == false && boot_frame(1.80).usual_keys, "キーの説明は 1.80 秒で替わる");
    check(end.open == 1 && end.reveal.marks == 1 && end.reveal.first == 1 && end.reveal.second == 1 &&
              end.reveal.third == 1 && end.log == 0 && !end.logo_shown && !end.line_shown,
          "2.05 秒で、ふだんの画面と同じになる");
}

void test_boot_steps() {
    Boot boot = boot_at(ready(), 0);
    check(boot.showing() && boot.switching() && boot.switch_seconds() == 0, "全部終わった瞬間から切り替わる");
    boot = boot_at(ready(), 2.0);
    const bool before = boot.showing();
    boot.update(ready(), false, 1500 + 2050);
    check(before && !boot.showing() && !boot.cut_short(), "2.05 秒で終わる");
    boot.update(ready(), false, 9000);
    check(!boot.showing(), "一度終わったら、もう出さない");

    LinkState lost = ready();
    lost.status->controller_connected = false;
    for (const double seconds : {-0.8, 1.0}) {
        const std::string when = seconds < 0 ? "起動中" : "切り替わり中";
        Boot urgent = boot_at(ready(), seconds);
        urgent.update(ready(), true, 1510 + seconds * 1000);
        check(!urgent.showing() && urgent.cut_short(), when + "でも、非常停止・飛行中ならすぐやめる");
        Boot broken = boot_at(ready(), seconds);
        broken.update(lost, false, 1510 + seconds * 1000);
        check(broken.showing() == (seconds < 0), when + (seconds < 0 ? "に切れたら、点検へ戻る" : "に切れたら、すぐやめる"));
    }
    /// needs_attention の3つの条件が、本物の状態からも効く
    LinkState estop = ready(), flight = ready(), broken = ready();
    estop.status->estop_latched = true;
    flight.status->drone.latest->state = 3;
    broken.problem = "通信係を起動できません";
    bool all = true;
    for (const LinkState& link : {estop, flight, broken}) all = all && needs_attention(link, make_flight_view(link));
    check(all, "非常停止・飛行中・通信係の失敗は、すぐ見せる知らせ");
}

void test_leaving() {
    for (const double seconds : {-1.0, 0.9}) {
        const std::string when = seconds < 0 ? "起動中：" : "切り替わり中：";
        const auto press = [&](const Event& event) {
            ScreenState s = make_screen_state(90, 48, ready());
            s.boot = boot_at(ready(), seconds);
            s.on_boot_key(event);
            return s;
        };
        const auto goes_to = [&](const Event& event, Page page) {
            const ScreenState s = press(event);
            return !s.boot.showing() && s.boot.cut_short() && s.page == page;
        };
        check(goes_to(Event::Return, Page::flight) && goes_to(Event::Character('1'), Page::flight) &&
                  goes_to(Event::Character('2'), Page::params) && goes_to(Event::Character('3'), Page::settings),
              when + "Enter・1・2・3 ですぐ移る");
        bool stays = true;
        for (const char c : std::string("rcdqs+ ")) stays = stays && press(Event::Character(c)).boot.showing();
        check(stays && press(Event::ArrowDown).boot.showing() && !press(Event::Character('d')).details,
              when + "ほかのキーは何もしない");

        ScreenState s = make_screen_state(90, 48, ready());
        s.boot = boot_at(ready(), seconds);
        bool nothing = !s.uses_a_button();
        for (const PadAction a : {PadAction::up, PadAction::increase, PadAction::submit, PadAction::cancel}) {
            nothing = nothing && s.on_pad(a, ready(), 0).empty() && s.boot.showing() && s.page == Page::flight;
        }
        check(nothing, when + "A などは画面で使わない");
        s.on_pad(PadAction::next_page, ready(), 0);
        check(!s.boot.showing() && s.page == Page::flight, when + "RB で Flight へ移る");
    }
    ScreenState s = make_screen_state(90, 48, ready());
    check(!s.on_boot_key(Event::Character('2')) && s.page == Page::flight, "終わったあとのキーは、ふだんの画面に渡す");
}

std::vector<std::string> lines_at(int columns, int rows, double seconds, ftxui::Box* box = nullptr) {
    ScreenState state = make_screen_state(columns, rows, ready());
    state.boot = boot_at(ready(), seconds);
    return screen_text(columns, rows, state, ready(), box);
}

bool has(const std::vector<std::string>& lines, const std::string& word) {
    for (const std::string& line : lines) {
        if (line.find(word) != std::string::npos) return true;
    }
    return false;
}

void test_boot_text(int columns, int rows) {
    const std::string name = std::format("{}×{}：", columns, rows);
    const auto booting = lines_at(columns, rows, -0.52);
    bool all = has(booting, "BOOTING    LINK ok   PAD ok   MOTORS --    CTRL --    SAT") && has(booting, "Preflight  6/10") &&
               has(booting, "Reading parameters");
    for (const char* row : {"[ok] link app   GSLink", "[ok] gamepad    Xbox Wireless Controller", "[ok] sticks     centered",
                            "[ok] e-stop     not pressed", "[ok] drone      192.168.1.50", "[ok] imu        responding",
                            "[..] params     reading", "[--] battery", "[--] motors", "[--] standby"}) {
        all = all && has(booting, row);
    }
    check(all && !booting[0].starts_with("  drone") && !has(booting, "[1] Flight"), name + "起動中の文字が全部出て、上の行は出ない");
    check(booting.back().find(kBootKeys) == 2, name + "一番下に、飛ばすキーを出す");

    const auto at_ready = lines_at(columns, rows, 0);
    check(has(at_ready, "STANDBY    LINK ok   PAD ok   MOTORS off   CTRL PID   SAT") && has(at_ready, "Ready") &&
              has(at_ready, "Preflight  10/10") && has(at_ready, "[ok] standby    ready"),
          name + "全部終わると STANDBY と Ready");
    const auto fading = lines_at(columns, rows, 0.5);
    check(has(fading, "[ok] params") && !has(fading, "[1] Flight") && !has(fading, "Attitude") &&
              fading.back().find("Ctrl+C: quit") == 2,
          name + "0.5 秒：点検ログが消えていく途中");
    const auto squashing = lines_at(columns, rows, 0.9);
    check(squashing[0].starts_with("  drone") && has(squashing, "STANDBY    LINK ok") && !has(squashing, "Preflight") &&
              !has(squashing, "[1] Flight"),
          name + "0.9 秒：上の2行だけ");
    const auto line = lines_at(columns, rows, 1.1);
    check(!has(line, "Attitude") && !has(line, "Throttle"), name + "1.1 秒：計器の文字はまだ");
    const auto marks = lines_at(columns, rows, 1.7);
    check(has(marks, "Attitude") && has(marks, "Throttle") && has(marks, "[1] Flight") && !has(marks, "Motors") &&
              marks.back().find("  Ctrl+C: quit") == 0,
          name + "1.7 秒：Throttle まで");
    const auto last = lines_at(columns, rows, 1.9);
    check(has(last, "Motors") && has(last, "Battery") && last.back().find("1/2/3: screen") == 2, name + "1.9 秒：全部");

    ftxui::Box during, after;
    lines_at(columns, rows, 1.0, &during);
    const auto end = lines_at(columns, rows, 2.05, &after);
    const ScreenState usual = make_screen_state(columns, rows, ready());
    check(end == screen_text(columns, rows, usual, ready()), name + "終わりは、ふだんの画面と同じ文字");
    check(during.x_min == after.x_min && during.y_min == after.y_min && during.x_max == after.x_max &&
              during.y_max == after.y_max,
          name + "計器の場所は、途中でも動かない");
}

void test_stuck_reason_fits() {
    LinkState link = ready();
    link.status->drone.latest.reset();
    link.status->drone.last_log_age_s.reset();
    ScreenState state = make_screen_state(80, 24, link);
    state.boot = Boot(0);
    for (double now = 0; now < 5000; now += 100) state.boot.update(link, false, now);
    const auto lines = screen_text(80, 24, state, link);
    check(has(lines, "[..] drone      searching  機体（192.168.1.50）からログが届いていません") && has(lines, "[--] standby"),
          "80×24 に、進まない理由が入る");
    link.status->controller_connected = false;
    link.status->controller_name = std::string(200, 'x');
    const auto narrow = screen_text(40, 24, state, link);
    check(has(narrow, "[..] drone      searching") && has(narrow, "[--] standby"), "狭い窓では、理由の終わりを切る");
}

void test_boot_layout() {
    const auto layout = [](int columns, int rows) { return choose_boot_layout({columns, rows, 16, 34.4}, 10); };
    const BootLayout wide = layout(122, 36);
    check(wide.logo_top > 0.8 && near(wide.logo_rows, 8.25) && near(wide.logo_columns, 78) && wide.state_row == 10 &&
              wide.gap_below_state == 1 && wide.gap_above_checks == 1,
          "広い窓では、仕様書の大きさ");
    bool fits = true;
    for (int rows = 14; rows <= 40; ++rows) {
        for (int columns = 60; columns <= 130; ++columns) {
            const BootLayout l = layout(columns, rows);
            fits = fits && l.state_row + l.gap_below_state + l.gap_above_checks + 14 <= rows &&
                   l.logo_top + l.logo_rows <= l.state_row + 1e-9 && l.logo_columns <= columns - 4 + 1e-9 &&
                   near(l.logo_columns / 78, l.logo_rows / 8.25);
        }
    }
    check(fits, "どの大きさでも、ロゴと点検ログが窓に収まり、ロゴの形がゆがまない");
    check(layout(80, 24).logo_rows > 7 && layout(80, 15).logo_rows == 0, "80×24 ではロゴを出し、低い窓では出さない");
}

/// 絵を描いて、画素を調べる。
struct Painted {
    BootPicture picture;
    std::vector<std::uint8_t> rgba;

    Painted(int columns, int rows, double seconds, const std::optional<Telemetry>& telemetry = Telemetry{}) {
        ftxui::Box box;
        lines_at(columns, rows, 1.0, &box);
        const kitty::Placement place{box.x_min, box.y_min, box.x_max - box.x_min + 1, box.y_max - box.y_min + 1};
        const TerminalSize terminal{columns, rows, 16, 34.4};
        picture = boot_picture(terminal, choose_boot_layout(terminal, 10),
                               seconds < 0 ? std::nullopt : std::optional(place));
        rgba.resize(picture.bytes());
        BootPainter().paint(picture, boot_frame(seconds), seconds < 0, 0, telemetry, Limits{}, rgba);
    }
    const std::uint8_t* at(double x, double y) const {
        return &rgba[(static_cast<std::size_t>(y) * static_cast<std::size_t>(picture.width_px) +
                      static_cast<std::size_t>(x)) * 4];
    }
    bool is(double x, double y, int r, int g, int b) const {
        const std::uint8_t* p = at(x, y);
        return std::abs(p[0] - r) <= 2 && std::abs(p[1] - g) <= 2 && std::abs(p[2] - b) <= 2 && p[3] == 255;
    }
};

void test_boot_picture() {
    const Painted booting(122, 36, -1);
    const PixelRect& logo = booting.picture.logo;
    const auto dot = [&](int column, int row) { return std::pair((column + 0.5) * 24, logo.y + (row + 0.5) * 25.5); };
    const auto [x, y] = dot(48, 2);
    check(logo.width == 1248 && std::abs(logo.height - 280.5) < 0.01, "ロゴの1ドットは 24×25.5 画素");
    check(booting.is(x, y, 60, 132, 219), "光の来ていないドットは青");
    check(booting.at(dot(2, 2).first + 24, 2)[3] == 0, "ロゴの外は透明");
    const auto [x1, y1] = dot(1, 0);
    check(booting.at(x1 + 12, y1)[3] == 255, "ドットの間にすき間が無い");

    const Painted ready_logo(122, 36, 0);
    check(ready_logo.is(x, y, 230, 230, 239), "全部終わったら、ロゴは白1色");

    for (const auto& [columns, rows] : {std::pair(122, 36), std::pair(80, 24), std::pair(90, 48)}) {
        const std::string name = std::format("{}×{}：", columns, rows);
        const Painted line(columns, rows, 1.2), half(columns, rows, 1.4), end(columns, rows, 2.05);
        const PixelRect& to = *line.picture.instruments;
        const double horizon = line.picture.horizon_y();
        check(line.is(to.x + to.width - 3, horizon, 255, 255, 255) && line.at(to.x + to.width + 2, horizon)[3] == 0 &&
                  line.is(1, horizon, 255, 255, 255),
              name + "縮んだ線の両端が、姿勢計の両端と同じ");
        check(half.is(1, horizon, 255, 255, 255) && half.is(to.width / 2, horizon - 10, 51, 115, 199) &&
                  half.is(to.width / 2, horizon + 10, 133, 87, 43) && half.at(to.width / 2, to.y + 3)[3] == 0,
              name + "線の場所から上下に開く");

        // 終わりの絵を、ふだんの計器の絵と画素で比べる
        const int width = static_cast<int>(to.width), height = InstrumentPainter::height_for(width);
        std::vector<std::uint8_t> usual(static_cast<std::size_t>(width * height * 4));
        InstrumentPainter().paint(Telemetry{}, Limits{}, width, usual);
        double difference = 0;
        for (int v = 0; v < height; ++v) {
            for (int u = 0; u < width * 4; ++u) {
                const double v_there = std::min(to.y + (v + 0.5) * to.height / height, end.picture.height_px - 1.0);
                difference += std::abs(end.at(to.x, v_there)[u] - usual[static_cast<std::size_t>(v * width * 4 + u)]);
            }
        }
        difference /= width * height * 4;
        check(difference < 2.5, name + std::format("終わりの絵は、ふだんの計器とほぼ同じ（平均の差 {:.2f}/255）", difference));
    }
}

void test_follow_attitude() {
    Telemetry tilted;
    tilted.attitude.pitch = tilted.target.pitch = 0.3;  // 機首下げ。境目は上がる
    const Painted opening(122, 36, 1.45, tilted), end(122, 36, 1.80, tilted);
    const double x = 6, horizon = opening.picture.horizon_y();
    check(opening.is(x, horizon, 255, 255, 255), "開いている間は水平");
    check(end.is(x, horizon - 20, 133, 87, 43), "目盛りが出たら、本当の姿勢になる");
}

void test_fade() {
    ScreenState state = make_screen_state(122, 36, ready());
    state.boot = boot_at(ready(), 0.475);
    ftxui::Screen screen(122, 36);
    ftxui::Box box;
    ftxui::Render(screen, build_screen(state, ready(), ImageCounts{}, box));
    const auto& color = screen.PixelAt(2, 10).foreground_color;
    check(screen.PixelAt(2, 10).character == "S" && color != theme::kBright && color != theme::kBackground,
          "消える途中の文字は、背景との間の色");
    state.boot = boot_at(ready(), 1.0);
    ftxui::Screen hidden(122, 36);
    ftxui::Render(hidden, build_screen(state, ready(), ImageCounts{}, box));
    bool blank = true;
    for (int y = 4; y < 35; ++y) {
        for (int x = 0; x < 122; ++x) {
            const auto& cell = hidden.PixelAt(x, y);
            blank = blank && (cell.character.empty() || cell.character == " ") &&
                    cell.background_color == ftxui::Color(ftxui::Color::Default);
        }
    }
    check(blank, "見えないところには、文字も背景の色も残さない");
}

}  // namespace

void test_boot() {
    test_each_check();
    test_check_values();
    test_pace();
    test_timeline();
    test_boot_steps();
    test_leaving();
    test_boot_layout();
    for (const auto& [columns, rows] : {std::pair(80, 24), std::pair(122, 36), std::pair(90, 48)}) {
        test_boot_text(columns, rows);
    }
    test_stuck_reason_fits();
    test_boot_picture();
    test_follow_attitude();
    test_fade();
}
