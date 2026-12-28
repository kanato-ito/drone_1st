#include "param_screen.hpp"

#include <format>
#include <ftxui/screen/string.hpp>
#include <numbers>

#include "theme.hpp"

using ftxui::Color;
using ftxui::Element;
using ftxui::filler;
using ftxui::hbox;
using ftxui::text;
using ftxui::vbox;
using namespace theme;

namespace {

constexpr int kPidValueWidth = 7;
constexpr int kPidNameWidth = 10;
constexpr int kListValueWidth = 10;
constexpr int kListNameWidth = 23;
constexpr int kUnitWidth = 13;
constexpr int kDefaultWidth = 8;

Element fixed(const Element& e, int width) { return e | ftxui::size(ftxui::WIDTH, ftxui::EQUAL, width); }

// ---- 上の2行：設定の接続と、今変えられるか ----

TonedText connection(const LinkState& link) {
    const ParamStatus status = link.params.value_or(ParamStatus{});
    const std::string target = status.host.value_or("—") + ":47003";
    if (!link.params) return {"waiting for GSLink", Tone::dim};
    if (params_connected(link)) return {"connected " + target, Tone::good};
    switch (status.connection) {
        case ParamConnection::no_host: return {kNoDroneHost, Tone::warning};
        case ParamConnection::failed:
            return {target + " につながりません", Tone::warning};
        case ParamConnection::connecting: return {"connecting " + target, Tone::dim};
        case ParamConnection::connected: return {"設定の知らせが途切れています", Tone::warning};
    }
    return {};
}

Element title_row(const ParamPage& page, const LinkState& link) {
    const std::size_t changed = page.edits().changes(entries_of(link)).size();
    const std::size_t busy = link.params ? link.params->in_flight + link.params->queued : 0;
    return hbox({heading("Params"), text("  "), toned(connection(link)), filler(),
                 busy > 0 ? dim_text(std::format("busy {}  ", busy)) : text(""),
                 colored(std::format("{} changed", changed), changed > 0 ? kYellow : kGray)});
}

Element state_row(const LinkState& link) {
    if (link.params && link.params->connection == ParamConnection::failed) {
        return colored("変更できません：" + link.params->failure, kOrange);
    }
    const std::string blocker = param_change_blocker(link);
    if (!blocker.empty()) return colored(blocker, kOrange);
    return hbox({colored("ready to change", kGreen), text("   "), text("    ") | ftxui::bgcolor(kField),
                 dim_text(" editable"),
                 dim_text(pad_state(link) ? "   RB:tab D-pad:move LT/RT:-/+ A:review/send" : "") | ftxui::xflex_shrink});
}

// ---- 1つの欄 ----

Element mark(ParamMark m) {
    switch (m) {
        case ParamMark::none: return text(" ");
        case ParamMark::waiting: return colored("~", kGray);
        case ParamMark::rejected: return colored("×", kRed);
        case ParamMark::unreadable: return colored("?", kOrange);
        case ParamMark::accepted: return colored("✓", kGreen);
    }
    return text(" ");
}

/// マスごとに分けた文字（Utf8ToGlyphs。全角の字は「字」と「空」の2マス）の、from から to の手前までをつなぐ。
std::string join(const std::vector<std::string>& cells, std::size_t from, std::size_t to) {
    std::string all;
    for (std::size_t i = from; i < to; ++i) all += cells[i];
    return all;
}

/// 入りきらなければ、終わりを「…」にする（全体は下の説明に出る）。
std::string shortened(const std::string& value, int width) {
    const auto cells = ftxui::Utf8ToGlyphs(value);
    const auto room = static_cast<std::size_t>(width);
    return cells.size() <= room ? value : join(cells, 0, room - 1) + "…";
}

/// 入力中の文字とカーソル。入りきらなければ、打っている終わりの側を見せる。
std::string typed(const TextInput& input, int width) {
    const auto cells = ftxui::Utf8ToGlyphs(input.text());
    const std::size_t room = static_cast<std::size_t>(width) - 1;
    return join(cells, cells.size() > room ? cells.size() - room : 0, cells.size()) + "_";
}

/// 欄の色。文字の色で値の様子（変えた・条件に合わない）を、背景で変えられるか・選んでいるかを表す。
struct CellColors {
    Color text;
    std::optional<Color> background;
};

CellColors cell_colors(const ParamDef& def, const ParamPage& page, const LinkState& link) {
    const bool selected = &def == &page.selected();
    const bool changeable = param_change_blocker(link).empty();
    const bool invalid = page.edits().is_invalid(def, entries_of(link));
    const bool changed = page.edits().is_changed(def, entries_of(link));
    if (selected && page.mode() == ParamPage::Mode::input) return {Color::Black, kTyping};
    if (selected) {  // 目立つように塗りつぶす。黄と赤の意味は、背景の色として残す
        const Color plain = changeable ? kSelected : kSelectedLocked;
        return {Color::Black, invalid ? kRed : changed ? kYellow : plain};
    }
    const Color plain = changeable ? kBright : kLocked;
    return {invalid ? kRed : changed ? kYellow : plain, changeable ? std::optional(kField) : std::nullopt};
}

/// 値と印。選んでいる欄は、画面を送るときの目印（focus）にもする。
Element cell(const ParamDef& def, const ParamPage& page, const LinkState& link, int width) {
    const ParamEntries& entries = entries_of(link);
    const bool selected = &def == &page.selected();
    const bool typing = selected && page.mode() == ParamPage::Mode::input;
    const std::string content = typing ? typed(page.input(), width) : shortened(page.edits().text(def, entries), width);
    const CellColors colors = cell_colors(def, page, link);
    Element value = hbox({filler(), colored(content, colors.text)}) | ftxui::size(ftxui::WIDTH, ftxui::EQUAL, width);
    if (colors.background) value = value | ftxui::bgcolor(*colors.background);
    if (selected || page.edits().is_changed(def, entries)) value = value | ftxui::bold;
    const Element both = hbox({value, mark(page.edits().mark(def, entries))});
    return selected ? both | ftxui::focus : both;
}

// ---- PID の表と、種類ごとの一覧 ----

Element pid_table(PidLoop loop, const ParamPage& page, const LinkState& link) {
    const auto name = [](const char* t) { return fixed(label(t), kPidNameWidth); };
    std::vector<Element> axes = {name("")};
    for (const char* axis : kPidAxisNames) axes.push_back(label(std::format("{:>{}}  ", axis, kPidValueWidth)));
    std::vector<Element> rows = {
        heading(loop == PidLoop::angle ? "PID angle (outer): rad -> rad/s" : "PID rate (inner): rad/s -> g"),
        hbox(axes)};
    for (int term = 0; term < kPidTerms; ++term) {
        std::vector<Element> row = {name(kPidTermNames[term])};
        for (int axis = 0; axis < kPidAxes; ++axis) {
            row.push_back(cell(*find_param(pid_id(loop, axis, term)), page, link, kPidValueWidth));
            if (axis + 1 < kPidAxes) row.push_back(text(" "));
        }
        rows.push_back(hbox(row));
    }
    return vbox(rows);
}

/// 単位。rad には、度に直した値も添える。
std::string unit_text(const ParamDef& def, const ParamPage& page, const LinkState& link) {
    const auto value = page.edits().value(def, entries_of(link));
    if (def.unit != "rad" || !value) return def.unit;
    return std::format("rad ({:.1f}°)", *value * 180 / std::numbers::pi);
}

/// 幅が足りないときは、右端の条件だけを縮める（欄の位置をそろえておくため。条件の全体は下の説明に出る）。
Element list_row(const ParamDef& def, const ParamPage& page, const LinkState& link) {
    return hbox({fixed(label(def.name()), kListNameWidth), cell(def, page, link, kListValueWidth), text(" "),
                 fixed(value(unit_text(def, page, link)), kUnitWidth),
                 fixed(dim_text(format_value(def, def.default_value)), kDefaultWidth),
                 dim_text(rule_text(def)) | ftxui::xflex_shrink});
}

/// 種類の見出し。右に、一覧の列の名前を添える。
Element group_row(const std::string& group) {
    return hbox({fixed(heading(group), kListNameWidth + kListValueWidth + 2 + kUnitWidth),
                 fixed(dim_text("default"), kDefaultWidth), dim_text("rule")});
}

Element table(const ParamPage& page, const LinkState& link) {
    const Element outer = pid_table(PidLoop::angle, page, link), inner = pid_table(PidLoop::rate, page, link);
    std::vector<Element> rows;
    if (page.side_by_side()) {
        rows = {hbox({outer, text("  "), inner})};
    } else {
        rows = {outer, inner};
    }
    std::string group = "PID";
    for (const ParamDef& def : all_params()) {
        if (def.id < kPidIEnable) continue;
        if (def.group != group) {
            rows.push_back(text(""));
            rows.push_back(group_row(def.group));
            group = def.group;
        }
        rows.push_back(list_row(def, page, link));
    }
    return vbox(rows);
}

// ---- 送る前の確認と、保存した組の一覧 ----

/// 選んでいる行が見えるように送る一覧
Element scroll_list(std::vector<Element> rows, std::size_t selected) {
    rows[selected] = rows[selected] | ftxui::inverted | ftxui::focus;
    return vbox(rows) | ftxui::yframe;
}

Element confirm_list(const ParamPage& page) {
    std::vector<Element> rows;
    for (const ParamPage::Change& c : page.confirming()) {
        const std::string before = c.before ? format_value(*c.def, *c.before) : "?";
        rows.push_back(hbox({fixed(label(c.def->key), 32), value(std::format("{:>10} -> ", before)),
                             colored(format_value(*c.def, c.after), kYellow) | ftxui::bold, value(" " + c.def->unit)}));
    }
    const std::string title = std::format("Send {} change{}?", rows.size(), rows.size() == 1 ? "" : "s");
    const std::string position = std::format("  {}/{}", page.list_row() + 1, rows.size());
    return vbox({hbox({heading(title), dim_text(position)}), scroll_list(rows, page.list_row()) | ftxui::flex});
}

Element set_list(const ParamPage& page) {
    std::vector<Element> rows;
    for (const std::string& name : page.set_names()) rows.push_back(value(name));
    const std::string position = std::format("  {}/{}  (values go into the table, not to the drone)",
                                             page.list_row() + 1, rows.size());
    return vbox({hbox({heading("Open set"), dim_text(position)}), scroll_list(rows, page.list_row()) | ftxui::flex});
}

Element body(const ParamPage& page, const LinkState& link) {
    if (page.mode() == ParamPage::Mode::confirm) return confirm_list(page);
    if (page.mode() == ParamPage::Mode::choose_set) return set_list(page);
    return table(page, link) | ftxui::vscroll_indicator | ftxui::yframe;
}

// ---- 選んでいる欄の説明 ----

/// 最後の変更の結果か、読めなかった理由
TonedText last_result(const ParamDef& def, const ParamEntry& entry) {
    if (entry.read_error) return {"読み出し：" + *entry.read_error, Tone::warning};
    if (!entry.last_write) return {"last write: none", Tone::dim};
    const ParamWriteResult& w = *entry.last_write;
    const std::string sent = "last write: " + format_value(def, w.requested) + "  ";
    if (w.accepted()) return {sent + "accepted", Tone::good};
    if (!was_refused(w)) return {sent + "waiting", Tone::dim};
    return {sent + refusal_text(w), Tone::danger};
}

std::vector<Element> selected_rows(const ParamPage& page, const LinkState& link) {
    const ParamDef& def = page.selected();
    const auto found = entries_of(link).find(def.id);
    const ParamEntry entry = found == entries_of(link).end() ? ParamEntry{} : found->second;
    const std::string unit = def.unit.empty() ? "" : "  " + unit_text(def, page, link);
    const std::string kind = def.kind == ParamKind::f32 ? "" : "  integer";
    return {hbox({colored(def.key, kBright) | ftxui::bold,
                  label(std::format("  ID {}{}{}  step {}", def.id, unit, kind, def.step))}),
            hbox({label("now "), value(entry.value ? format_value(def, *entry.value) : "?"), label("  default "),
                  value(format_value(def, def.default_value)), label("  rule "), value(rule_text(def))}),
            toned(last_result(def, entry))};
}

/// 入力の行と、最後の操作の結果
Element prompt_row(const ParamPage& page) {
    const auto field = [&page](const std::string& name) {
        const Element typed = colored(page.input().text(), kBright);
        return hbox({heading(name), page.input().selected() ? typed | ftxui::inverted : typed,
                     text(" ") | ftxui::inverted, text("  "), toned(page.notice())});
    };
    switch (page.mode()) {
        case ParamPage::Mode::input: return field("New value: ");
        case ParamPage::Mode::save_name: return field("Save as: ");
        case ParamPage::Mode::overwrite:
            return colored(std::format("「{}」はもうあります。上書きしますか", page.input().text()), kOrange);
        default: return toned(page.notice());
    }
}

}  // namespace

Element param_screen(const ParamPage& page, const LinkState& link) {
    std::vector<Element> rows = {title_row(page, link), state_row(link), body(page, link) | ftxui::flex};
    const bool listing = page.mode() == ParamPage::Mode::confirm || page.mode() == ParamPage::Mode::choose_set;
    if (!listing) {
        for (const Element& row : selected_rows(page, link)) rows.push_back(row);
    }
    rows.push_back(prompt_row(page));
    return vbox(rows);
}

std::string param_keys(const ParamPage& page, const LinkState& link) {
    const std::string confirm_pad = pad_state(link) ? " | A: send  X: cancel" : "";
    switch (page.mode()) {
        case ParamPage::Mode::input: return "Enter: set | Esc: cancel";
        case ParamPage::Mode::confirm: return "Enter: send | Esc: cancel | Up/Down: scroll" + confirm_pad;
        case ParamPage::Mode::save_name: return "Enter: save | Esc: cancel";
        case ParamPage::Mode::overwrite: return "Enter: overwrite | Esc: back to name";
        case ParamPage::Mode::choose_set: return "Enter: open | Esc: cancel | Up/Down: choose";
        case ParamPage::Mode::browse: break;
    }
    const bool rebooted = link.params && link.params->drone_rebooted;
    return std::string(rebooted ? "a:ack reboot " : "") +
           "Enter:edit +/-:step u/U:undo/all s:send w:save o:open R:reload";
}
