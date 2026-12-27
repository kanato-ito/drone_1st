// Params と Settings の画面の判断：項目の表、変更の管理、カーソル、キーの動き、値の組の保存。
#include <unistd.h>

#include <algorithm>
#include <cstdlib>
#include <format>
#include <fstream>
#include <nlohmann/json.hpp>
#include <set>

#include "../tools/screen_text.hpp"
#include "check.hpp"
#include "link_json.hpp"
#include "param_page.hpp"
#include "settings_page.hpp"
#include "theme.hpp"

namespace fs = std::filesystem;
using ftxui::Event;
using nlohmann::json;

namespace {

constexpr std::time_t kNow = 1'700'000'000;  // 2023-11-14T22:13:20Z

const ParamDef& def(std::uint16_t id) { return *find_param(id); }

/// 全項目が既定値で、読めている状態
ParamEntries default_entries() {
    ParamEntries entries;
    for (const ParamDef& d : all_params()) entries[d.id].value = d.default_value;
    return entries;
}

/// 設定がつながり、機体が STANDBY で、値が全部読めている状態
LinkState ready_link() {
    LinkState link = state_from("status_flight");
    link.status->drone.latest->state = static_cast<std::uint8_t>(DroneState::standby);
    ParamStatus params;
    params.connection = ParamConnection::connected;
    params.host = link.status->drone.host;
    params.entries = default_entries();
    link.params = params;
    link.params_age_s = 0;
    return link;
}

// ---- 項目の表 ----

/// 単位のうち、画面の言葉（英語）に直したものを、Swift の表の書き方に戻す。
std::string swift_unit(const std::string& unit) {
    if (unit == "g (gravity)") return "g（重力）";
    if (unit == "cycles") return "周期";
    return unit;
}

std::string swift_kind(ParamKind kind) {
    return kind == ParamKind::f32 ? "float" : kind == ParamKind::u32 ? "u32" : "u16";
}

/// Swift の表が書き出した見本と、全項目を突き合わせる。
void test_table() {
    const json table = json::parse(sample("param_table"));
    const json& items = table.at("items");
    check(items.size() == all_params().size(), std::format("項目の数が Swift と同じ（{}）", all_params().size()));
    for (std::size_t i = 0; i < std::min(items.size(), all_params().size()); ++i) {
        const ParamDef& d = all_params()[i];
        const json& s = items[i];
        const bool same = s.at("id") == d.id && s.at("key") == d.key && s.at("kind") == swift_kind(d.kind) &&
                          static_cast<float>(s.at("defaultValue").get<double>()) == d.default_value &&
                          s.at("unit") == swift_unit(d.unit);
        const auto all = [&](const char* list, bool expected) {
            return std::ranges::all_of(s.at(list), [&](const json& v) {
                return accepts(d, static_cast<float>(v.get<double>())) == expected;
            });
        };
        check(same && all("accepted", true) && all("refused", false), "表が Swift と同じ：" + d.key);
    }
    bool relations = true;
    for (const json& set : table.at("sets")) {
        ParamValues values;
        for (const ParamDef& d : all_params()) values[d.id] = d.default_value;
        for (const json& c : set.at("changes")) values[c.at("id")] = static_cast<float>(c.at("value").get<double>());
        relations = relations && broken_relations(values).empty() == set.at("valid").get<bool>();
    }
    check(relations && table.at("sets").size() == 31, "項目どうしの条件が Swift と同じ");
}

void test_values() {
    check(format_value(def(20), 0.8F) == "0.8" && format_value(def(1), 4) == "4" &&
              format_value(def(101), 1.0472F) == "1.0472" && format_value(def(102), 4'000'000) == "4000000",
          "値は一番短い書き方にする");
    check(parse_value(def(20), "0.85") == 0.85F && parse_value(def(20), "1e-3") == 0.001F, "数を読む");
    bool refused = true;
    for (const char* text : {"", "abc", "1.2.3", "0x10", "inf", "nan", "1e99", "1 2", "--1"}) {
        refused = refused && !parse_value(def(20), text);
    }
    check(refused && !parse_value(def(102), "500.5"), "数でないもの・整数の項目の小数は読まない");
    check(rule_text(def(53)) == "0 < x <= 1" && rule_text(def(101)) == "0 < x <= pi, x > tilt_takeover_rad" &&
              rule_text(def(23)) == "x >= 0, x <= out_limit" && rule_text(def(125)) == "x < v_max, x <= v_low",
          "条件を記号で書く");
}

void test_steps() {
    bool clean = true;
    float up = 0.8F;
    for (int i = 0; i < 200; ++i) up = stepped(def(20), up, +1).value();
    float down = up;
    for (int i = 0; i < 200; ++i) {
        down = stepped(def(20), down, -1).value();
        clean = clean && format_value(def(20), down).size() <= 5;
    }
    check(clean && format_value(def(20), up) == "10.8" && down == 0.8F, "+/- をくり返しても端数が出ない");
    check(stepped(def(100), 0.5236F, +1) == 0.53F && stepped(def(100), 0.5236F, -1) == 0.52F,
          "半端な値からは、次の刻みの倍数へ");
    check(!stepped(def(53), 1, +1) && !stepped(def(53), 0.05F, -1) && !stepped(def(1), 0, -1) &&
              stepped(def(1), 0.1F, -1) == 0.0F,
          "条件の外へは出さない");
    bool steps = true;
    for (const ParamDef& d : all_params()) {
        const auto next = stepped(d, d.default_value, +1);
        steps = steps && d.step > 0 && (d.kind == ParamKind::f32 || d.step == static_cast<long>(d.step)) &&
                (next || d.default_value == d.range.max);
    }
    check(steps, "どの項目も既定値から増やせ、整数の項目は整数の刻み");
}

/// 両方を上げるときも下げるときも、途中で i_limit > out_limit にならない順番で送る。
void test_safe_order() {
    ParamValues current;
    for (const ParamDef& d : all_params()) current[d.id] = d.default_value;
    const auto safe = [&current](const std::vector<ParamWrite>& writes) {
        ParamValues values = current;
        const auto ordered = in_safe_order(writes, current);
        return ordered.size() == writes.size() && std::ranges::all_of(ordered, [&values](const ParamWrite& w) {
                   values[w.id] = w.value;
                   return broken_relations(values).empty();
               });
    };
    check(safe({{23, 7}, {24, 8}}) && safe({{24, 0.5F}, {23, 0.4F}}), "i_limit と out_limit を送る順番");
    check(safe({{125, 5}, {120, 5.5F}, {124, 6}}) && safe({{124, 2}, {120, 1.5F}, {125, 1}}), "電圧の3つを送る順番");
}

// ---- 変更の管理 ----

void test_edits() {
    ParamEntries entries = default_entries();
    ParamEdits edits;
    check(edits.text(def(20), entries) == "0.8" && edits.text(def(20), {}) == "?", "欄には機体の値。読めなければ ?");
    edits.set_text(def(20), " 0.9 ", entries);
    check(edits.is_changed(def(20), entries) && edits.changes(entries) == std::vector<ParamWrite>{{20, 0.9F}},
          "書き換えた値だけを送る");
    edits.set_text(def(20), "0.80", entries);
    check(edits.empty(), "機体の値に戻したら、変更は無かったことになる");
    edits.set_text(def(102), "500.5", entries);
    check(edits.is_changed(def(102), entries) && edits.is_invalid(def(102), entries) &&
              edits.problems(entries).size() == 1 && edits.changes(entries).empty(),
          "読めない文字は、変更として残し、送れない理由を出す");
    edits.discard(102);
    edits.set_text(def(23), "7", entries);
    check(edits.is_invalid(def(23), entries) && edits.problems(entries).size() == 1, "項目どうしの条件も、送る前に見る");
    check(edits.problems(entries).front() == "pid.rate[roll].i_limit <= out_limit に合いません", "合わない条件を記号で出す");
    edits.set_text(def(24), "8", entries);
    check(!edits.is_invalid(def(23), entries) && edits.problems(entries).empty(), "両方を変えて条件に合えば送れる");
    edits.discard_all();
    check(edits.empty(), "全部戻す");
}

ParamEntry replied(float value, float requested, std::uint8_t code, std::uint32_t serial) {
    ParamEntry e;
    e.value = value;
    e.last_write = ParamWriteResult{requested, code, std::nullopt, serial};
    return e;
}

void test_reconcile() {
    ParamEntries entries = default_entries();
    ParamEdits edits;
    edits.set_text(def(20), "0.9", entries);
    edits.set_text(def(21), "1.5", entries);
    edits.mark_sent(edits.changes(entries), entries);

    entries[20].pending = true;
    entries[20].last_write = ParamWriteResult{0.9F, std::nullopt, kWaitingToSend, 1};
    edits.reconcile(entries);
    check(!edits.empty() && edits.mark(def(20), entries) == ParamMark::waiting, "返事を待つ間は消さない");

    entries[20] = replied(0.9F, 0.9F, 0, 1);
    entries[21] = replied(1, 1.5F, 2, 2);
    edits.reconcile(entries);
    check(!edits.is_changed(def(20), entries) && edits.mark(def(20), entries) == ParamMark::accepted, "受け付けたら消す");
    check(edits.text(def(21), entries) == "1.5" && edits.mark(def(21), entries) == ParamMark::rejected &&
              refusal_text(*entries[21].last_write) == "拒否：範囲外か、条件に合いません",
          "拒否されたら、書き換えを残して印と理由を出す");
    edits.set_text(def(21), "1.4", entries);
    check(edits.mark(def(21), entries) == ParamMark::none, "別の値に直したら、拒否の印は消える");
    entries[20].value = 0.8F;
    check(edits.mark(def(20), entries) == ParamMark::none, "再起動で値が戻ったら、受け付けの印は消える");
    entries[22].value.reset();
    entries[22].read_error = "x";
    check(edits.mark(def(22), entries) == ParamMark::unreadable, "読めない項目の印");

    // 前の変更の返事（通し番号が同じ）を、今送った分の返事と間違えない
    ParamEdits again;
    entries[20] = replied(0.9F, 0.9F, 0, 5);
    again.set_text(def(20), "1", entries);
    again.mark_sent(again.changes(entries), entries);
    again.reconcile(entries);
    check(again.is_changed(def(20), entries), "前の返事では片づけない");
}

// ---- カーソル ----

void test_cursor() {
    using enum ParamCursor::Move;
    ParamCursor c;
    const auto go = [&c](std::initializer_list<ParamCursor::Move> moves, bool wide) {
        for (const auto m : moves) c.move(m, wide);
        return c.id();
    };
    check(c.id() == 1 && go({up, left}, true) == 1, "左上から始まり、端で止まる");
    check(go({right, right}, true) == 13 && go({right}, true) == 20, "外側の yaw の右は、内側の roll");
    check(go({down, down, down, down, down}, true) == 25 && go({down}, true) == 38 && go({down}, true) == 40,
          "表の下は一覧へつながる");
    check(go({up, up}, true) == 25, "一覧から戻ると、元の列");
    for (int i = 0; i < 100; ++i) c.move(down, true);
    check(c.id() == 150 && all_params().back().id == 150, "一番下で止まる");
    ParamCursor narrow;
    for (int i = 0; i < 6; ++i) narrow.move(down, false);
    check(narrow.id() == 20, "上下に並べた表では、外側の下が内側");
    std::set<std::uint16_t> seen;
    for (int column = 0; column < 6; ++column) {
        ParamCursor walk;
        for (int i = 0; i < column; ++i) walk.move(right, true);
        for (int i = 0; i < 100; ++i) {
            seen.insert(walk.id());
            walk.move(down, true);
        }
    }
    check(seen.size() == all_params().size(), "どの欄にも行ける");
}

/// 左右の動きは、行をまたいで次の行・前の行へ続く。
void test_cursor_wraps() {
    using enum ParamCursor::Move;
    ParamCursor c;
    const auto go = [&c](ParamCursor::Move move, int times, bool wide) {
        for (int i = 0; i < times; ++i) c.move(move, wide);
        return c.id();
    };
    check(go(right, 5, true) == 32 && go(right, 1, true) == 2, "横並び：右端で右なら、次の行の左端");
    check(go(down, 1, true) == 3 && go(up, 1, true) == 2, "またいだあとの上下は、移った先の列で動く");
    check(go(left, 1, true) == 32 && go(down, 1, true) == 33, "横並び：左端で左なら、前の行の右端");
    c = {};
    check(go(right, 2, false) == 13 && go(right, 1, false) == 2 && go(left, 1, false) == 13,
          "縦積み：外側の表だけで行をまたぐ");
    check(go(down, 5, false) == 18 && go(right, 1, false) == 20 && go(left, 1, false) == 18,
          "縦積み：外側の最後と内側の最初がつながる");
    for (const bool wide : {true, false}) {
        const std::string layout = wide ? "横並び：" : "縦積み：";
        c = {};
        check(go(left, 1, wide) == 1, layout + "最初の欄で左なら動かない");
        check(go(right, 36, wide) == 38 && go(right, 1, wide) == 40 && go(left, 2, wide) == 37,
              layout + "表と一覧の境目を、両方向にまたぐ");
        c = {};
        std::vector<std::uint16_t> forward = {c.id()};
        while (forward.size() < all_params().size()) forward.push_back(go(right, 1, wide));
        check(std::set(forward.begin(), forward.end()).size() == all_params().size(), layout + "右だけで全項目を1回ずつ通る");
        check(c.id() == 150 && go(right, 1, wide) == 150, layout + "最後の欄で右なら動かない");
        std::vector<std::uint16_t> back = {c.id()};
        while (back.size() < all_params().size()) back.push_back(go(left, 1, wide));
        std::ranges::reverse(back);
        check(back == forward, layout + "左で逆の順に戻る");
    }
}

// ---- 変えてよいとき ----

void test_blocker() {
    check(param_change_blocker(ready_link()).empty(), "つながっていて STANDBY なら変えられる");
    const auto blocked = [](auto change, const std::string& reason) {
        LinkState link = ready_link();
        change(link);
        const std::string blocker = param_change_blocker(link);
        return blocker.find(reason) != std::string::npos && ftxui::string_width(blocker) <= 76;
    };
    check(blocked([](LinkState& l) { l.params.reset(); }, "接続がありません") &&
              blocked([](LinkState& l) { l.params->connection = ParamConnection::connecting; }, "接続がありません"),
          "設定がつながっていなければ変えられない");
    check(blocked([](LinkState& l) { l.params_age_s = 3; }, "接続がありません") &&
              blocked([](LinkState& l) { l.status_age_s = 1; }, "接続がありません"),
          "知らせが途切れたら変えられない");
    check(blocked([](LinkState& l) { l.params->host = "10.0.0.9"; }, "接続がありません"), "相手を変えた直後は変えられない");
    check(blocked([](LinkState& l) { l.status->drone.last_log_age_s = 1; }, "ログが届いていません"),
          "ログが古ければ変えられない");
    check(blocked([](LinkState& l) { l.status->drone.latest->state = 3; }, "FLIGHT") &&
              blocked([](LinkState& l) { l.status->drone.latest->state = 1; }, "コントローラーをつなぐ"),
          "STANDBY でなければ変えられない");
}

// ---- キーの動き ----

/// 画面にキーを打つ。送るものは最後の1打のものだけ返す。
struct Typist {
    ParamPage page;
    LinkState link = ready_link();

    explicit Typist(const fs::path& folder) : page(folder) {}

    std::vector<LinkRequest> press(const Event& key) {
        auto requests = page.on_key(key, link, kNow);
        page.update(link, true, 0);
        return requests;
    }
    std::vector<LinkRequest> type(const std::string& keys) {
        std::vector<LinkRequest> requests;
        for (const char c : keys) requests = press(Event::Character(c));
        return requests;
    }
    std::string text(std::uint16_t id) const { return page.edits().text(def(id), entries_of(link)); }
    /// 知らせに word が入っていて、80 文字の窓で終わりまで読めるか
    bool says(const std::string& word) const {
        const std::string& text = page.notice().text;
        return text.find(word) != std::string::npos && ftxui::string_width(text) <= 76;
    }
};

std::vector<ParamWrite> writes_in(const std::vector<LinkRequest>& requests) {
    if (requests.size() != 1 || !std::holds_alternative<request::WriteParams>(requests[0])) return {};
    return std::get<request::WriteParams>(requests[0]).writes;
}

using Mode = ParamPage::Mode;

void test_input_keys(const fs::path& folder) {
    Typist t(folder);
    t.press(Event::Return);
    check(t.page.takes_all_keys() && t.page.input().text() == "4", "Enter で入力を始める");
    t.type("5.5");
    check(t.page.input().text() == "5.5", "打ち始めると、元の値と入れ替わる");
    t.press(Event::Escape);
    check(!t.page.takes_all_keys() && t.text(1) == "4", "Esc で入力をやめる");
    t.press(Event::Return);
    t.press(Event::Backspace);
    t.type("123rcds");
    check(t.page.mode() == Mode::input && t.page.input().text() == "123rcds", "入力中は、どのキーも文字になる");
    t.press(Event::Return);
    check(t.text(1) == "123rcds" && t.type("s").empty() && t.page.mode() == Mode::browse && t.says("数として読めません"),
          "読めない値があれば、確認を出さず理由を出す");
    t.type("u");
    check(t.text(1) == "4", "u でその欄を戻す");
    t.type("+++-");
    check(t.text(1) == "4.2", "+/- で刻みずつ");
    t.press(Event::ArrowRight);
    t.type("-U");
    check(t.page.edits().empty(), "U で全部戻す");
}

void test_blocked_keys(const fs::path& folder) {
    Typist t(folder);
    t.link.status->drone.latest->state = 3;
    t.press(Event::Return);
    check(t.page.mode() == Mode::browse && t.says("FLIGHT"), "飛行中は Enter が効かず、理由を出す");
    t.type("+");
    check(t.page.edits().empty() && t.says("FLIGHT"), "飛行中は +/- が効かない");
    t.link = ready_link();
    t.page.update(t.link, true, 0);
    check(t.page.notice().text.empty(), "変えられるようになったら、「変更できません」の知らせは消える");
    t.press(Event::Return);
    t.type("5");
    t.link.status->drone.latest->state = 3;
    t.press(Event::Return);
    check(t.page.mode() == Mode::input && t.page.input().text() == "5" && t.page.edits().empty(),
          "入力中に飛行に入ったら、確定できない（打った文字は残る）");
}

void test_send_keys(const fs::path& folder) {
    Typist t(folder);
    t.type("s");
    check(t.page.mode() == Mode::browse && t.says("no changes"), "変更が無ければ、確認を出さない");
    t.type("+");
    t.type("s");
    check(t.page.mode() == Mode::confirm && t.page.confirming().size() == 1 && t.page.confirming()[0].before == 4.0F &&
              t.page.confirming()[0].after == 4.1F,
          "s で、変わる欄と前後の値を並べる");
    t.type("+123u");
    check(t.page.mode() == Mode::confirm && t.text(1) == "4.1", "確認の間は、値を変えられない");
    t.press(Event::Escape);
    check(t.page.mode() == Mode::browse && t.text(1) == "4.1", "Esc で送らずに戻る");

    t.type("s");
    check(writes_in(t.press(Event::Return)) == std::vector<ParamWrite>{{1, 4.1F}}, "Enter で、確認した値だけを送る");
    check(t.press(Event::Return).empty(), "送ったあとの Enter では、もう送らない");
    t.press(Event::Escape);

    t.type("s");
    t.link.status->drone.latest->state = 3;
    check(t.press(Event::Return).empty() && t.says("FLIGHT"), "Enter の瞬間に変えられなければ、送らない");
    t.link = ready_link();
    t.type("s");
    t.link.params->entries[1].value = 3;
    check(t.press(Event::Return).empty() && t.says("機体の値が変わりました"), "確認の間に機体の値が変わったら、送らない");
    t.type("s");
    t.link.params->entries[1].pending = true;
    t.press(Event::Escape);
    t.type("s");
    check(t.page.mode() == Mode::browse && t.says("返事を待っている"), "返事を待つ間は、重ねて送らない");
}

void test_other_keys(const fs::path& folder) {
    Typist t(folder);
    const auto read = t.type("R");
    check(read.size() == 1 && std::holds_alternative<request::ReadParams>(read[0]), "R で読み直す");
    const auto seen = t.type("a");
    check(seen.size() == 1 && std::holds_alternative<request::AcknowledgeReboot>(seen[0]), "a で再起動の知らせを消す");
    t.link.params->connection = ParamConnection::connecting;
    check(t.type("R").empty() && t.says("読み直せません"), "つながっていなければ、読み直せない理由を出す");
    t.link = ready_link();
    t.link.params->drone_rebooted = true;
    const auto alerts = make_flight_view(t.link).alerts;
    check(std::ranges::any_of(alerts, [](const TonedText& a) {
              return a.text == "機体が再起動し、パラメータは既定値に戻っています";
          }),
          "再起動の知らせは、どの画面でも出る警告の行に出す");
}

// ---- 値の組 ----

void test_set_format() {
    const ParamSet set = read_param_set(sample("param_set"));
    check(set.name == "試験台1" && set.saved_at == kNow &&
              set.items == std::vector<ParamSet::Item>{{20, "pid.rate[roll].kp", 0.9F},
                                                       {102, "safety.comm_timeout_ms", 500}},
          "Swift が書いた値の組を読む");
    // C++ が書いたものを Swift の試験が読む。形を変えたら UPDATE_LINK_SAMPLES=1 で作り直す
    if (std::getenv("UPDATE_LINK_SAMPLES") != nullptr) {
        std::ofstream(std::string(SAMPLES_DIR) + "/param_set_cpp.json") << write_param_set(set);
    }
    check(write_param_set(set) == sample("param_set_cpp"), "書いた値の組が、Swift で確かめた見本と同じ");
    int refused = 0;
    for (const char* text : {"", "{", "[]", R"({"format":"other"})", R"({"format":"d1params","version":2})",
                             R"({"format":"d1params","version":1,"name":"a","savedAt":"x","items":[]})",
                             R"({"format":"d1params","version":1,"name":"a","savedAt":"2023-11-14T22:13:20Z"})"}) {
        try {
            read_param_set(text);
        } catch (const std::runtime_error&) {
            ++refused;
        }
    }
    check(refused == 7, "壊れた・違う版のファイルは、理由つきで断る");
}

void test_set_names() {
    bool refused = true;
    for (const char* name : {"", ".hidden", "../a", "a/b", "/tmp/a", "a:b", "a\nb"}) {
        refused = refused && !set_name_problem(name).empty();
    }
    check(refused && !set_name_problem(std::string(300, 'a')).empty(), "フォルダの外に書ける名前などを断る");
    check(set_name_problem("試験台 1").empty() && default_set_name(kNow).starts_with("params-2023111"), "使える名前");
}

void test_save_and_open(const fs::path& folder) {
    Typist t(folder);
    t.type("o");
    check(t.page.mode() == Mode::browse && t.says("保存した組がありません"), "組が無いときの知らせ");
    t.type("+w");
    check(t.page.mode() == Mode::save_name && t.page.input().text().starts_with("params-"), "w で名前を聞く");
    t.type("a/b");
    t.press(Event::Return);
    check(t.page.mode() == Mode::save_name && t.says("使えません"), "使えない名前は保存しない");
    t.press(Event::Escape);
    t.type("wbench");
    t.press(Event::Return);
    check(t.page.mode() == Mode::browse && t.says("saved 75") && fs::exists(folder / "bench.json"), "保存する");

    t.type("+wbench");
    t.press(Event::Return);
    check(t.page.mode() == Mode::overwrite, "同じ名前なら、上書きの前に聞く");
    t.press(Event::Escape);
    check(t.page.mode() == Mode::save_name && ParamSetFolder(folder).load("bench").items[0].value == 4.1F,
          "Esc なら、前のファイルはそのまま");
    t.press(Event::Return);
    t.press(Event::Return);
    check(ParamSetFolder(folder).load("bench").items[0].value == 4.2F, "Enter で上書きする");

    Typist other(folder);
    other.type("o");
    check(other.page.mode() == Mode::choose_set && other.page.set_names() == std::vector<std::string>{"bench"},
          "o で一覧を出す（書きかけのファイルは出さない）");
    check(other.press(Event::Return).empty() && other.text(1) == "4.2" && other.says("1 differ"),
          "読み込んでも欄に入るだけで、送らない");
}

void test_unknown_items() {
    ParamEdits edits;
    const ParamSet set{.name = "a", .saved_at = 0, .items = {{999, "old.param", 1}, {21, "pid.rate[roll].kx", 3}, {20, "pid.rate[roll].kp", 1.2F}}};
    const auto result = edits.load(set, default_entries());
    check(result.changed == 1 && result.skipped.size() == 2, "表に無い・名前が合わない項目は使わず、知らせる");
}

// ---- Settings ----

void test_settings() {
    LinkState link = ready_link();
    SettingsPage page;
    const auto type = [&](const std::string& keys) {
        for (const char c : keys) page.on_key(Event::Character(c), link, "10.0.0.2");
    };
    page.on_key(Event::Return, link, "10.0.0.2");
    type("1.2.3");
    check(page.takes_all_keys() && !page.on_key(Event::Return, link, "") && page.editing() &&
              page.notice().text.find("読めません") != std::string::npos,
          "IP として読めなければ知らせて、入力を続ける");
    type(".4");
    check(page.on_key(Event::Return, link, "") == "1.2.3.4" && !page.editing(), "Enter で IP を決める");
    page.on_key(Event::Return, link, "1");
    page.on_key(Event::Backspace, link, "1");
    check(page.on_key(Event::Return, link, "1") == "", "空なら「何も送らない」");
    check(page.on_key(Event::Character('f'), link, "") == "127.0.0.1", "f でにせの機体");

    page.on_key(Event::Return, link, "10.0.0.2");
    link.status->drone.latest->state = 3;
    check(!page.on_key(Event::Return, link, "") && page.editing(), "入力中に飛行に入ったら、変えられない");
    page.on_key(Event::Escape, link, "");
    check(!page.on_key(Event::Character('f'), link, "") && page.notice().text.find("飛行中") != std::string::npos &&
              ftxui::string_width(page.notice().text) <= 76,
          "飛行中は f も効かず、理由を出す");
    page.on_key(Event::Return, link, "");
    check(!page.editing(), "飛行中は入力を始められない");
}

// ---- 画面の並び ----

std::string joined(int columns, int rows, const ScreenState& state, const LinkState& link) {
    std::string all;
    for (const std::string& line : screen_text(columns, rows, state, link)) all += line + "\n";
    return all;
}

bool has(const std::string& all, const std::vector<std::string>& words) {
    return std::ranges::all_of(words, [&all](const std::string& w) { return all.find(w) != std::string::npos; });
}

ScreenState params_state(int columns, int rows, const LinkState& link, const fs::path& folder) {
    ScreenState state = make_screen_state(columns, rows, link);
    state.page = Page::params;
    state.params = ParamPage(folder);
    state.params.update(link, columns >= 80, 0);
    return state;
}

void test_params_screen(const fs::path& folder) {
    const LinkState link = ready_link();
    const std::vector<std::string> always = {"STANDBY", "LINK ok", "connected 192.168.1.50:47003", "ready to change",
                                             "rule x >= 0", "R:reload", "Ctrl+C: quit"};
    for (const auto& [columns, rows] : {std::pair{80, 24}, {100, 40}, {72, 24}}) {
        ScreenState state = params_state(columns, rows, link, folder);
        const std::string name = std::format("Params {}×{}：", columns, rows);
        const std::string top = joined(columns, rows, state, link);
        check(has(top, always) && has(top, {"PID angle", "out_limit", "pid.angle[roll].kp", "ID 1"}), name + "表と説明");
        if (columns >= 80) check(has(top, {"editable   RB:tab D-pad:move LT/RT:-/+ A:review/send"}), name + "コントローラーの説明");
        const std::string titles = top.substr(top.find("PID angle"), 60);  // 同じ行に2つの見出しがあるか
        check((titles.find("PID rate") != std::string::npos) == (columns >= 80), name + "幅があれば左右に並べる");
        for (int i = 0; i < 100; ++i) state.params.on_key(Event::ArrowDown, link, kNow);
        check(has(joined(columns, rows, state, link), {"Comm", "log_every_n   ", "comm.log_every_n", "1 <= x <= 100"}),
              name + "選んだ欄が見えるように送る");
    }
}

/// 「変えられる欄」の背景が付いているマスの数
int field_cells(const ScreenState& state, const LinkState& link) {
    ftxui::Screen screen(100, 40);
    ftxui::Box box;
    ftxui::Render(screen, build_screen(state, link, ImageCounts{}, box));
    int n = 0;
    for (int y = 0; y < screen.dimy(); ++y) {
        for (int x = 0; x < screen.dimx(); ++x) n += screen.PixelAt(x, y).background_color == theme::kField ? 1 : 0;
    }
    return n;
}

void test_field_background(const fs::path& folder) {
    LinkState link = ready_link();
    ScreenState state = params_state(100, 40, link, folder);
    state.drone_host = "192.168.1.50";
    ScreenState settings = state;
    settings.page = Page::settings;
    check(field_cells(state, link) > 36 * 7 && field_cells(settings, link) == 15, "変えられる欄には背景を付ける");
    link.status->drone.latest->state = 3;
    check(field_cells(state, link) == 0 && field_cells(settings, link) == 0, "変えられないときは背景を付けない");
}

/// 画面の中で、背景が color のマスの文字をつないだもの
std::string text_on(const ScreenState& state, const LinkState& link, const ftxui::Color& color) {
    ftxui::Screen screen(80, 24);
    ftxui::Box box;
    ftxui::Render(screen, build_screen(state, link, ImageCounts{}, box));
    std::string all;
    for (int y = 0; y < screen.dimy(); ++y) {
        for (int x = 0; x < screen.dimx(); ++x) {
            const auto& pixel = screen.PixelAt(x, y);
            if (pixel.background_color == color) all += pixel.character.empty() ? " " : pixel.character;
        }
    }
    return all;
}

void test_selected_cell(const fs::path& folder) {
    LinkState link = ready_link();
    ScreenState state = params_state(80, 24, link, folder);
    const auto press = [&](const Event& key) {
        state.params.on_key(key, link, kNow);
        state.params.update(link, true, 0);
    };
    check(text_on(state, link, theme::kSelected) == "      4", "選んでいる欄は、欄の幅いっぱいを強い色で塗る");
    press(Event::Return);
    for (const char c : std::string("0.125")) press(Event::Character(c));
    check(text_on(state, link, theme::kTyping) == " 0.125_", "入力中の文字を、欄の中にも右寄せで出す");
    for (const char c : std::string("6789")) press(Event::Character(c));
    check(text_on(state, link, theme::kTyping) == "256789_", "長い入力は、終わりの側を見せる");
    press(Event::Return);
    check(text_on(state, link, theme::kYellow) == "0.1256…",
          "変えた欄を選んでいるときは黄で塗る");
    press(Event::Character('u'));
    link.status->drone.latest->state = 3;
    check(text_on(state, link, theme::kSelectedLocked) == "      4", "変えられないときも、選んでいる欄は分かる");
}

void test_confirm_screen(const fs::path& folder) {
    LinkState link = ready_link();
    ScreenState state = params_state(80, 24, link, folder);
    // 40 件変えて、一覧が窓に入らないようにする
    for (int i = 0; i < 40; ++i) {
        state.params.on_key(Event::Character('+'), link, kNow);
        state.params.on_key(Event::ArrowDown, link, kNow);
    }
    state.params.on_key(Event::Character('s'), link, kNow);
    const auto count = state.params.confirming().size();
    std::string all = joined(80, 24, state, link);
    check(count > 20 && has(all, {std::format("Send {} changes?", count), "pid.angle[roll].kp", "4 -> 4.1",
                                  "Enter: send", "LINK ok"}),
          std::format("確認には件数を必ず出す（{} 件）", count));
    for (int i = 0; i < 100; ++i) state.params.on_key(Event::ArrowDown, link, kNow);
    all = joined(80, 24, state, link);
    check(has(all, {std::format("{}/{}", count, count), state.params.confirming().back().def->key}),
          "確認の終わりまで送れる");
    link.status->drone.latest->state = 3;
    state.asking_quit = true;
    check(has(joined(80, 24, state, link), {"A: send  X: cancel"}), "確認の間、コントローラーでの送り方も出る");
    check(has(joined(80, 24, state, link), {"もう一度 Ctrl+C で終わります"}), "確認の間も、終わるときの確認が見える");
}

void test_settings_screen(const fs::path& folder) {
    const LinkState link = ready_link();
    ScreenState state = params_state(80, 24, link, folder);
    state.page = Page::settings;
    check(has(joined(80, 24, state, link), {"未設定（機体へは何も送りません）", "47001", "47002", "47003", "drone_logs",
                                            "gslink.log", "/tmp/a.d1log", "f: use 127.0.0.1", "Ctrl+C: quit"}),
          "Settings 80×24：全部が入る");
    state.drone_host = "192.168.1.50";
    check(has(joined(80, 24, state, link), {"IP          192.168.1.50"}), "Settings：今の IP");
}

}  // namespace

void test_params() {
    test_table();
    test_values();
    test_steps();
    test_safe_order();
    test_edits();
    test_reconcile();
    test_cursor();
    test_cursor_wraps();
    test_blocker();
    const fs::path folder = fs::temp_directory_path() / std::format("console_params-{}", getpid());
    test_input_keys(folder);
    test_blocked_keys(folder);
    test_send_keys(folder);
    test_other_keys(folder);
    test_set_format();
    test_set_names();
    test_save_and_open(folder);
    test_unknown_items();
    test_settings();
    test_params_screen(folder);
    test_field_background(folder);
    test_selected_cell(folder);
    test_confirm_screen(folder);
    test_settings_screen(folder);
    fs::remove_all(folder);
}
