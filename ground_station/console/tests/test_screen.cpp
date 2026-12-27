// 文字の画面の並び：窓の大きさを変えても欠けないか、値が無いときの出し方
#include <format>
#include <set>

#include "../tools/screen_text.hpp"
#include "big_text.hpp"
#include "check.hpp"

namespace {

std::string joined(int columns, int rows, const ScreenState& state, const LinkState& link,
                   ftxui::Box* box = nullptr) {
    std::string all;
    for (const std::string& line : screen_text(columns, rows, state, link, box)) all += line + "\n";
    return all;
}

int count(const std::string& all, const std::string& word) {
    int n = 0;
    for (auto at = all.find(word); at != std::string::npos; at = all.find(word, at + 1)) ++n;
    return n;
}

bool each_once(const std::string& all, const std::vector<std::string>& words) {
    for (const std::string& word : words) {
        if (count(all, word) != 1) return false;
    }
    return true;
}

const std::vector<std::string> kAlways = {"drone ", "● REC 1:05  2.5 MB", "[1] Flight", "[3] Settings", "FLIGHT ",
                                          "LINK ok", "PAD ok", "MOTORS on", "CTRL policy", "SAT", "Ctrl+C: quit"};
const std::vector<std::string> kInstruments = {"Attitude", "Throttle", "▼ arm limit 5%", "Motors", "M1 ", "M4 ",
                                               " 0.38", "Battery"};
const std::vector<std::string> kDetails = {"+14.3°", "-7.2°", "+85.9°", "+28.6°", "L x -0.25 y +0.00", "R x +0.00 y +0.50",
                                           "arm (A)", "estop (B)", "disconnects 1", "late 1.5 ms", "dropped 4",
                                           "bad 1", "/tmp/a.d1log", "shown 0"};

void test_layout(int columns, int rows, bool details, bool instruments, bool big) {
    const std::string name = std::format("{}×{}{}：", columns, rows, details ? " 細かい数字" : "");
    const LinkState link = state_from("status_flight");
    const ScreenState state = make_screen_state(columns, rows, link, details);
    ftxui::Box box;
    const std::string all = joined(columns, rows, state, link, &box);
    check(each_once(all, kAlways), name + "上の行とキーの説明が全部出ている");
    check(state.shows_instruments() == instruments, name + (instruments ? "計器を出す" : "計器を隠す"));
    if (instruments) {
        const ImageSize& image = state.layout.image;
        check(box.x_max - box.x_min + 1 == image.columns && box.y_max - box.y_min + 1 == image.rows,
              name + "絵の場所が決めた大きさどおり");
        check(each_once(all, kInstruments), name + "右の欄が全部出ている");
        check((count(all, "3.90 V") == 0) == big, name + (big ? "大きな数字を使う" : "ふつうの数字を使う"));
    }
    if (details) check(each_once(all, kDetails), name + "細かい数字が全部出ている");
}

void test_layouts() {
    test_layout(90, 48, false, true, true);
    test_layout(90, 48, true, true, true);
    test_layout(150, 60, true, true, true);
    test_layout(80, 30, false, true, true);
    test_layout(80, 36, true, true, false);
    test_layout(80, 30, true, false, false);
    test_layout(80, 24, false, true, false);
    test_layout(80, 24, true, false, false);
}

/// 記録が長くなり、数が大きくなっても、80 文字の幅に入る。
void test_long_numbers() {
    LinkState link = state_from("status_flight");
    LinkStatus& s = *link.status;
    s.recording.seconds = 36'000;
    s.recording.bytes = 3'600'000'000;
    s.recording.file = "/Users/someone/Documents/drone_logs/20261227-161149.d1log";
    s.drone.records = 33'840'000;
    s.drone.missing_records = 123'456;
    s.drone.duplicate_packets = 1234;
    s.drone.bad_packets = 1234;
    s.drone.host = "192.168.100.200";
    s.drone.latest->dropped_total = 123'456;
    s.drone.latest->int1_missed = 12'345;
    const std::string all = joined(80, 30, make_screen_state(80, 30, link, true), link);
    check(each_once(all, {"● REC 10:00:00  3600.0 MB", "[3] Settings", "bad 1234", "dropped 123456", ".d1log"}),
          "大きな数でも 80 文字の幅に入る");
}

void test_no_log() {
    const LinkState link = state_from("status_empty");
    for (const auto& [rows, mark] : {std::pair{24, "—"}, std::pair{48, "▀▀▀ ▀▀▀ ▀▀▀"}}) {
        const std::string all = joined(90, rows, make_screen_state(90, rows, link), link);
        check(count(all, "NO LOG") == 1 && count(all, "0.00") == 0 && count(all, "0%") == 0 && count(all, mark) >= 2,
              std::format("値が無ければ 0 ではなく「—」（{} 行）", rows));
    }
}

void test_alerts() {
    const LinkState link = state_from("status_estop");
    for (const int columns : {80, 90}) {
        const std::string all = joined(columns, 24, make_screen_state(columns, 24, link), link);
        check(each_once(all, {"先に c で解除し、次に機体の電源を入れ直す", "非常停止：操縦者の非常停止",
                              "降下：通信途絶", "取り上げ：人の指示", "ほか "}),
              std::format("非常停止の理由が、{} 文字の幅に全部出る", columns));
    }
    ftxui::Screen screen(80, 24);
    ftxui::Box box;
    ftxui::Render(screen, build_screen(make_screen_state(80, 24, link), link, ImageCounts{}, box));
    check(screen.PixelAt(77, 2).background_color == ftxui::Color::RGB(200, 30, 30), "非常停止では、行の端まで赤い");
}

void test_other_pages() {
    const LinkState link = state_from("status_flight");
    ScreenState state = make_screen_state(80, 24, link);
    for (const Page page : {Page::params, Page::settings}) {
        state.page = page;
        const std::string all = joined(80, 24, state, link);
        check(each_once(all, kAlways) && count(all, "次の段階で作ります") == 1 && count(all, "Throttle") == 0,
              "ほかの画面でも上の行を出す");
    }
    state.page = Page::flight;
    state.splash = true;
    const std::string logo = joined(80, 24, state, link);
    bool only_logo = count(logo, "█▀▄ █▀▄ █▀█") == 1 && !state.shows_instruments();
    for (const std::string& word : kAlways) only_logo = only_logo && count(logo, word) == 0;
    check(only_logo, "起動してすぐは、ロゴだけを出す（上の行もキーの説明も無い）");
    state.splash = false;
    state.asking_quit = true;
    check(count(joined(80, 24, state, link), "もう一度 Ctrl+C で終わります") == 1, "終わるときの確認が 80 文字に入る");
}

/// 大きな数字は、どの行も同じ幅で、数字が変わっても幅が変わらない。
void test_big_text() {
    const auto width = [](const std::string& line) { return ftxui::string_width(line); };
    const auto lines = big_text("3.85V");
    check(width(lines[0]) == 17 && width(lines[1]) == 17 && width(lines[2]) == 17, "大きな数字の3行は同じ幅");
    bool same = true;
    for (const char c : std::string("0123456789%V- x")) {
        for (const std::string& line : big_text(std::string(1, c))) same = same && width(line) == 3;
    }
    check(same, "「.」のほかの字は横3文字ぶん");
}

/// バーが、1文字より細かく伸びるか。割合を少しずつ増やして、見た目が何通りあるか数える。
void test_bar_is_smooth() {
    LinkState link = state_from("status_flight");
    std::set<std::string> looks;
    for (int i = 0; i <= 600; ++i) {
        link.status->drone.latest->duty[0] = i * 0.001;
        for (const std::string& line : screen_text(90, 48, make_screen_state(90, 48, link), link)) {
            const auto at = line.find("M1 ");
            if (at != std::string::npos) looks.insert(line.substr(at, line.find(" 0.", at) - at));
        }
    }
    check(looks.size() >= 160, std::format("バーが、1文字あたり約8つの刻みで伸びる（{} 通り）", looks.size()));
}

}  // namespace

void test_screen() {
    test_layouts();
    test_long_numbers();
    test_no_log();
    test_alerts();
    test_other_pages();
    test_big_text();
    test_bar_is_smooth();
}
