#include "param_page.hpp"

#include <algorithm>
#include <format>

using ftxui::Event;

namespace {

/// 確認が出てから、コントローラーで送れるようになるまで。うっかり2度押しして、中身を見ずに送らないため。
constexpr double kConfirmReadMs = 500;

}  // namespace

const ParamEntries& entries_of(const LinkState& link) {
    static const ParamEntries none;
    return link.params ? link.params->entries : none;
}

void ParamPage::update(const LinkState& link, bool side_by_side, double now_ms) {
    side_by_side_ = side_by_side;
    if (mode_ == Mode::confirm && !confirm_shown_ms_) confirm_shown_ms_ = now_ms;
    edits_.reconcile(entries_of(link));
    if (notice_is_blocker_ && param_change_blocker(link).empty()) clear_notice();
}

void ParamPage::clear_notice() {
    notice_ = {};
    notice_is_blocker_ = false;
}

std::vector<LinkRequest> ParamPage::on_key(const Event& key, const LinkState& link, std::time_t now) {
    clear_notice();
    switch (mode_) {
        case Mode::browse: return on_browse_key(key, link, now);
        case Mode::input: on_input_key(key, link); break;
        case Mode::confirm: return on_confirm_key(key, link);
        case Mode::save_name: on_save_name_key(key, link, now); break;
        case Mode::overwrite: on_overwrite_key(key, link, now); break;
        case Mode::choose_set: on_choose_key(key, link); break;
    }
    return {};
}

std::vector<LinkRequest> ParamPage::on_pad(PadAction action, const LinkState& link, double now_ms) {
    switch (mode_) {
        case Mode::browse: on_browse_pad(action, link); break;
        case Mode::confirm: return on_confirm_pad(action, link, now_ms);
        case Mode::choose_set: scroll_by_pad(action, set_names_.size()); break;
        case Mode::input:
        case Mode::save_name:
        case Mode::overwrite: break;  // 文字の入力中と、上書きの確認中は使わない
    }
    return {};
}

void ParamPage::on_browse_pad(PadAction action, const LinkState& link) {
    clear_notice();
    switch (action) {
        case PadAction::up: return cursor_.move(ParamCursor::Move::up, side_by_side_);
        case PadAction::down: return cursor_.move(ParamCursor::Move::down, side_by_side_);
        case PadAction::left: return cursor_.move(ParamCursor::Move::left, side_by_side_);
        case PadAction::right: return cursor_.move(ParamCursor::Move::right, side_by_side_);
        case PadAction::decrease: return step(-1, link);
        case PadAction::increase: return step(+1, link);
        case PadAction::submit: return begin_confirm(link);
        case PadAction::cancel: return;     // 確認中だけ
        case PadAction::next_page: return;  // 画面の切り替えは ScreenState::on_pad
    }
}

ParamPage::Requests ParamPage::on_confirm_pad(PadAction action, const LinkState& link, double now_ms) {
    if (action == PadAction::submit) {
        if (!confirm_shown_ms_ || now_ms - *confirm_shown_ms_ < kConfirmReadMs) return {};
        clear_notice();
        return send(link);
    }
    if (action == PadAction::cancel) mode_ = Mode::browse;
    scroll_by_pad(action, confirming_.size());
    return {};
}

void ParamPage::scroll_by_pad(PadAction action, std::size_t rows) {
    if (action == PadAction::up) move_list(Event::ArrowUp, rows);
    if (action == PadAction::down) move_list(Event::ArrowDown, rows);
}

// ---- 欄を選んでいるとき ----

ParamPage::Requests ParamPage::on_browse_key(const Event& key, const LinkState& link, std::time_t now) {
    if (key == Event::ArrowUp) cursor_.move(ParamCursor::Move::up, side_by_side_);
    if (key == Event::ArrowDown) cursor_.move(ParamCursor::Move::down, side_by_side_);
    if (key == Event::ArrowLeft) cursor_.move(ParamCursor::Move::left, side_by_side_);
    if (key == Event::ArrowRight) cursor_.move(ParamCursor::Move::right, side_by_side_);
    if (key == Event::Return) begin_input(link);
    if (key.is_character() && key.character().size() == 1) return on_command_key(key.character().front(), link, now);
    return {};
}

ParamPage::Requests ParamPage::on_command_key(char key, const LinkState& link, std::time_t now) {
    switch (key) {
        case '+': step(+1, link); break;
        case '-': step(-1, link); break;
        case 'u': edits_.discard(cursor_.id()); break;
        case 'U': edits_.discard_all(); break;
        case 's': begin_confirm(link); break;
        case 'w': begin_save(now); break;
        case 'o': begin_choose(); break;
        case 'R': return reload(link);
        case 'a': return {request::AcknowledgeReboot{}};
        default: break;
    }
    return {};
}

/// 今変えてよいか。だめなら理由を出して false。
bool ParamPage::changeable(const LinkState& link) {
    const std::string blocker = param_change_blocker(link);
    if (blocker.empty()) return true;
    say(Tone::warning, blocker);
    notice_is_blocker_ = true;
    return false;
}

void ParamPage::step(int direction, const LinkState& link) {
    if (!changeable(link)) return;
    const ParamDef& def = selected();
    const auto value = edits_.value(def, entries_of(link));
    if (!value) return say(Tone::warning, "今の値が読めていないので、増減できません");
    const auto next = stepped(def, *value, direction);
    if (!next) return say(Tone::warning, std::format("これ以上は条件に合いません（{}）", rule_text(def)));
    edits_.set_text(def, format_value(def, *next), entries_of(link));
}

ParamPage::Requests ParamPage::reload(const LinkState& link) {
    if (!params_connected(link)) {
        say(Tone::warning, "読み直せません：設定の接続がありません");
        return {};
    }
    say(Tone::dim, "reading all parameters");
    return {request::ReadParams{}};
}

// ---- 値の入力 ----

void ParamPage::begin_input(const LinkState& link) {
    if (!changeable(link)) return;
    const std::string text = edits_.text(selected(), entries_of(link));
    input_.begin(text == "?" ? "" : text);
    mode_ = Mode::input;
}

void ParamPage::on_input_key(const Event& key, const LinkState& link) {
    if (key == Event::Escape) {
        mode_ = Mode::browse;
    } else if (key == Event::Return) {
        if (!changeable(link)) return;  // 打った文字は残しておく
        if (!input_.text().empty()) edits_.set_text(selected(), input_.text(), entries_of(link));
        mode_ = Mode::browse;
    } else {
        input_.on_event(key);
    }
}

// ---- 送る前の確認 ----

void ParamPage::begin_confirm(const LinkState& link) {
    const ParamEntries& entries = entries_of(link);
    if (!changeable(link)) return;
    if (const auto problems = edits_.problems(entries); !problems.empty()) {
        const std::string more = problems.size() > 1 ? std::format("　ほか {} 件", problems.size() - 1) : "";
        return say(Tone::danger, "送れません：" + problems.front() + more);
    }
    confirming_.clear();
    for (const ParamWrite& w : edits_.changes(entries)) {
        const auto entry = entries.find(w.id);
        const bool known = entry != entries.end();
        if (known && entry->second.pending) return say(Tone::warning, "返事を待っている項目があります。少し待ってください");
        confirming_.push_back({find_param(w.id), known ? entry->second.value : std::nullopt, w.value});
    }
    if (confirming_.empty()) return say(Tone::dim, "no changes to send");
    list_row_ = 0;
    confirm_shown_ms_.reset();
    mode_ = Mode::confirm;
}

ParamPage::Requests ParamPage::on_confirm_key(const Event& key, const LinkState& link) {
    if (key == Event::Return) return send(link);
    if (key == Event::Escape) mode_ = Mode::browse;
    move_list(key, confirming_.size());
    return {};
}

/// 確認に並べた値だけを送る。確認を出してから様子が変わっていたら、送らずに戻る。
ParamPage::Requests ParamPage::send(const LinkState& link) {
    const ParamEntries& entries = entries_of(link);
    mode_ = Mode::browse;
    if (!changeable(link)) return {};
    std::vector<ParamWrite> writes;
    ParamValues current;
    for (const auto& [id, entry] : entries) {
        if (entry.value) current[id] = *entry.value;
    }
    for (const Change& change : confirming_) {
        const auto now = current.find(change.def->id);
        const auto value = now == current.end() ? std::nullopt : std::optional(now->second);
        if (value != change.before) {
            say(Tone::warning, "送っていません：機体の値が変わりました。もう一度 s で確かめてください");
            return {};
        }
        writes.push_back({change.def->id, change.after});
    }
    writes = in_safe_order(std::move(writes), std::move(current));
    edits_.mark_sent(writes, entries);
    say(Tone::good, std::format("sent {}", writes.size()));
    return {request::WriteParams{writes}};
}

// ---- 値の組の保存 ----

void ParamPage::begin_save(std::time_t now) {
    input_.begin(default_set_name(now));
    mode_ = Mode::save_name;
}

void ParamPage::on_save_name_key(const Event& key, const LinkState& link, std::time_t now) {
    if (key == Event::Escape) {
        mode_ = Mode::browse;
    } else if (key != Event::Return) {
        input_.on_event(key);
    } else if (const std::string problem = set_name_problem(input_.text()); !problem.empty()) {
        say(Tone::danger, problem);
    } else if (folder_.exists(input_.text())) {
        mode_ = Mode::overwrite;
    } else {
        save(link, now);
    }
}

void ParamPage::on_overwrite_key(const Event& key, const LinkState& link, std::time_t now) {
    if (key == Event::Return) save(link, now);
    if (key == Event::Escape) mode_ = Mode::save_name;
}

void ParamPage::save(const LinkState& link, std::time_t now) {
    const ParamSet set = make_param_set(input_.text(), now, edits_, entries_of(link));
    if (set.items.empty()) return say(Tone::danger, "保存する値がありません（機体の値が読めていません）");
    try {
        folder_.save(set);
    } catch (const std::exception& e) {
        mode_ = Mode::save_name;  // 名前を直して、もう一度試せるようにする
        return say(Tone::danger, e.what());
    }
    mode_ = Mode::browse;
    const std::size_t missing = all_params().size() - set.items.size();
    if (missing == 0) return say(Tone::good, std::format("saved {} values: {}", set.items.size(), set.name));
    say(Tone::warning, std::format("保存しました：{}（値が分からない {} 件は入れていません）", set.name, missing));
}

// ---- 値の組の読み込み ----

void ParamPage::begin_choose() {
    set_names_ = folder_.names();
    if (set_names_.empty()) return say(Tone::warning, "保存した組がありません（w で保存できます）");
    list_row_ = 0;
    mode_ = Mode::choose_set;
}

void ParamPage::on_choose_key(const Event& key, const LinkState& link) {
    if (key == Event::Return) return load(link);
    if (key == Event::Escape) mode_ = Mode::browse;
    move_list(key, set_names_.size());
}

void ParamPage::load(const LinkState& link) {
    try {
        const ParamSet set = folder_.load(set_names_[list_row_]);
        const auto result = edits_.load(set, entries_of(link));
        mode_ = Mode::browse;
        if (result.skipped.empty()) {
            return say(Tone::good, std::format("loaded {}: {} differ, s to send", set_names_[list_row_], result.changed));
        }
        say(Tone::warning, std::format("{} 件が機体と違います。表に無い {} 件は使いません：{}", result.changed,
                                       result.skipped.size(), result.skipped.front()));
    } catch (const std::exception& e) {
        say(Tone::danger, e.what());
    }
}

void ParamPage::move_list(const Event& key, std::size_t size) {
    if (key == Event::ArrowUp && list_row_ > 0) --list_row_;
    if (key == Event::ArrowDown && list_row_ + 1 < size) ++list_row_;
}
