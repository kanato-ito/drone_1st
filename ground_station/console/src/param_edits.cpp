#include "param_edits.hpp"

#include <algorithm>
#include <format>

#include "param_set.hpp"

namespace {

const ParamEntry* find_entry(const ParamEntries& entries, std::uint16_t id) {
    const auto found = entries.find(id);
    return found == entries.end() ? nullptr : &found->second;
}

std::optional<float> current_value(const ParamEntries& entries, std::uint16_t id) {
    const ParamEntry* entry = find_entry(entries, id);
    return entry == nullptr ? std::nullopt : entry->value;
}

std::string trimmed(const std::string& text) {
    const auto first = text.find_first_not_of(' ');
    if (first == std::string::npos) return "";
    return text.substr(first, text.find_last_not_of(' ') - first + 1);
}

}  // namespace

bool was_refused(const ParamWriteResult& result) {
    if (result.accepted()) return false;
    return result.result_code || (result.message && *result.message != kWaitingToSend);
}

std::string refusal_text(const ParamWriteResult& result) {
    if (!result.result_code) return result.message.value_or("");
    switch (*result.result_code) {  // 番号は機体の cmd_result_t と同じ
        case 1: return "拒否：飛行指示待機（STANDBY）ではありません";
        case 2: return "拒否：範囲外か、条件に合いません";
        case 3: return "拒否：機体が忙しい";
        default: return std::format("不明な返事（{}）", *result.result_code);
    }
}

std::string ParamEdits::text(const ParamDef& def, const ParamEntries& entries) const {
    if (const auto edited = texts_.find(def.id); edited != texts_.end()) return edited->second;
    const auto current = current_value(entries, def.id);
    return current ? format_value(def, *current) : "?";
}

std::optional<float> ParamEdits::value(const ParamDef& def, const ParamEntries& entries) const {
    if (const auto edited = texts_.find(def.id); edited != texts_.end()) return parse_value(def, edited->second);
    return current_value(entries, def.id);
}

void ParamEdits::set_text(const ParamDef& def, const std::string& text, const ParamEntries& entries) {
    texts_[def.id] = trimmed(text);
    if (!is_changed(def, entries)) texts_.erase(def.id);
}

void ParamEdits::discard(std::uint16_t id) {
    texts_.erase(id);
    awaiting_.erase(id);
}

void ParamEdits::discard_all() {
    texts_.clear();
    awaiting_.clear();
}

bool ParamEdits::is_changed(const ParamDef& def, const ParamEntries& entries) const {
    if (!texts_.contains(def.id)) return false;
    const auto edited = value(def, entries);
    return !edited || edited != current_value(entries, def.id);
}

bool ParamEdits::is_invalid(const ParamDef& def, const ParamEntries& entries) const {
    if (!texts_.contains(def.id)) return false;
    const auto edited = value(def, entries);
    if (!edited || !accepts(def, *edited)) return true;
    return std::ranges::any_of(broken_relations(values_after(entries)), [&def](const ParamRelation& r) {
        return r.smaller == def.id || r.larger == def.id;
    });
}

ParamMark ParamEdits::mark(const ParamDef& def, const ParamEntries& entries) const {
    const ParamEntry* entry = find_entry(entries, def.id);
    if (entry == nullptr) return ParamMark::none;
    if (entry->pending) return ParamMark::waiting;
    const bool changed = is_changed(def, entries);
    const auto& last = entry->last_write;
    // 拒否の印は、いま入っている値が、まさに拒否された値のときだけ出す
    if (last && was_refused(*last) && changed && value(def, entries) == last->requested) return ParamMark::rejected;
    if (entry->read_error) return ParamMark::unreadable;
    // 再起動で既定値に戻ったら、前の変更の「受け付け」はもう当てはまらないので出さない
    if (last && last->accepted() && !changed && entry->value == last->requested) return ParamMark::accepted;
    return ParamMark::none;
}

std::vector<ParamWrite> ParamEdits::changes(const ParamEntries& entries) const {
    std::vector<ParamWrite> writes;
    for (const ParamDef& def : all_params()) {
        const auto edited = value(def, entries);
        if (is_changed(def, entries) && edited) writes.push_back({def.id, *edited});
    }
    return writes;
}

std::vector<std::string> ParamEdits::problems(const ParamEntries& entries) const {
    std::vector<std::string> list;
    for (const ParamDef& def : all_params()) {
        if (!is_changed(def, entries)) continue;
        const auto edited = value(def, entries);
        if (!edited) {
            list.push_back(std::format("{} の「{}」は{}として読めません", def.key, texts_.at(def.id),
                                       def.kind == ParamKind::f32 ? "数" : "整数"));
        } else if (!accepts(def, *edited)) {
            list.push_back(std::format("{} は {} に合いません", def.key, range_text(def.range)));
        }
    }
    for (const ParamRelation& relation : broken_relations(values_after(entries))) {
        list.push_back(relation.text() + " に合いません");
    }
    return list;
}

/// 変更を全部送ったあとの、機体の値。分からない項目は入らない。
ParamValues ParamEdits::values_after(const ParamEntries& entries) const {
    ParamValues values;
    for (const ParamDef& def : all_params()) {
        if (const auto v = value(def, entries)) values[def.id] = *v;
    }
    return values;
}

void ParamEdits::mark_sent(const std::vector<ParamWrite>& writes, const ParamEntries& entries) {
    for (const ParamWrite& w : writes) {
        const ParamEntry* entry = find_entry(entries, w.id);
        awaiting_[w.id] = entry != nullptr && entry->last_write ? entry->last_write->serial : 0;
    }
}

void ParamEdits::reconcile(const ParamEntries& entries) {
    std::erase_if(awaiting_, [&](const auto& item) {
        const auto& [id, sent_serial] = item;
        const ParamEntry* entry = find_entry(entries, id);
        // 通し番号が同じなら、前の変更の返事なので、まだ片づけない
        if (entry == nullptr || !entry->last_write || entry->last_write->serial == sent_serial || entry->pending) {
            return false;
        }
        const ParamDef* def = find_param(id);
        if (entry->last_write->accepted() && !is_changed(*def, entries)) texts_.erase(id);
        return true;
    });
}

ParamEdits::LoadResult ParamEdits::load(const ParamSet& set, const ParamEntries& entries) {
    LoadResult result;
    for (const ParamSet::Item& item : set.items) {
        const ParamDef* def = find_param(item.id);
        if (def == nullptr || def->key != item.key) {
            result.skipped.push_back(std::format("{}（{}）", item.key, item.id));
            continue;
        }
        set_text(*def, format_value(*def, item.value), entries);
        if (is_changed(*def, entries)) ++result.changed;
    }
    return result;
}
