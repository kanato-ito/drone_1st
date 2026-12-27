#pragma once

#include <string>
#include <vector>

#include "link_messages.hpp"
#include "param_table.hpp"

struct ParamSet;

/// 番号 → 機体の様子（通信係から届いたもの）
using ParamEntries = std::map<std::uint16_t, ParamEntry>;

/// 欄に付ける印
enum class ParamMark { none, waiting, rejected, unreadable, accepted };

/// 画面で書き換えた値（まだ機体に送っていないもの）。判断は Swift の ParamEdits と同じ。
///
/// 数として読めない文字も、直せるようにそのまま持つ。機体の今の値と同じになったら、書き換えは無かったことにする。
class ParamEdits {
public:
    bool empty() const { return texts_.empty(); }

    /// 欄に出す文字：書き換えた文字か、機体の今の値。どちらも無ければ "?"
    std::string text(const ParamDef& def, const ParamEntries& entries) const;

    /// 書き換えた値か、機体の今の値。読めない文字・分からない値なら空。
    std::optional<float> value(const ParamDef& def, const ParamEntries& entries) const;

    void set_text(const ParamDef& def, const std::string& text, const ParamEntries& entries);
    void discard(std::uint16_t id);
    void discard_all();

    /// 機体の今の値と違うか。読めない文字も「違う」とする。
    bool is_changed(const ParamDef& def, const ParamEntries& entries) const;

    /// 書き換えた値が、条件（ほかの項目との関係も）に合わないか。
    bool is_invalid(const ParamDef& def, const ParamEntries& entries) const;

    ParamMark mark(const ParamDef& def, const ParamEntries& entries) const;

    /// 送る変更（表の順）。読めない文字は入らない。
    std::vector<ParamWrite> changes(const ParamEntries& entries) const;

    /// 送れない理由（日本語）。無ければ送ってよい。
    std::vector<std::string> problems(const ParamEntries& entries) const;

    /// 送ったことを覚える。返事が来たら reconcile で片づける。
    void mark_sent(const std::vector<ParamWrite>& writes, const ParamEntries& entries);

    /// 返事が来た変更を片づける：受け付けられて機体の値が同じになったら消す。拒否されたものは、直せるように残す。
    void reconcile(const ParamEntries& entries);

    struct LoadResult {
        int changed = 0;                   ///< 機体の今の値と違う項目の数
        std::vector<std::string> skipped;  ///< 表に無い・名前が合わないので使わなかった項目
    };
    /// 保存した組を欄に入れる。送るのは、人が確かめてから。
    LoadResult load(const ParamSet& set, const ParamEntries& entries);

private:
    ParamValues values_after(const ParamEntries& entries) const;

    std::map<std::uint16_t, std::string> texts_;       ///< 番号 → 書き換えた文字
    std::map<std::uint16_t, std::uint32_t> awaiting_;  ///< 送った番号 → そのとき見えていた返事の通し番号
};

/// 機体が拒否した・届かなかった変更か（まだ送る順番を待っているだけなら false）。
bool was_refused(const ParamWriteResult& result);

/// 拒否された・届かなかった理由（日本語）
std::string refusal_text(const ParamWriteResult& result);
