#pragma once

#include <ftxui/component/event.hpp>

#include "flight_view.hpp"
#include "pad_input.hpp"
#include "param_cursor.hpp"
#include "param_edits.hpp"
#include "param_set.hpp"
#include "text_input.hpp"

/// Params の画面の動き：どのキーで何が起きるか。描くのは param_screen.cpp。
///
/// 端末にも時計にも触らない（今の時刻は引数で渡す）。機体へ送るものは、戻り値で返す。
class ParamPage {
public:
    enum class Mode {
        browse,     ///< ふつう：欄を選ぶ
        input,      ///< 値を入力している
        confirm,    ///< 送る変更を確かめている
        save_name,  ///< 保存する名前を入力している
        overwrite,  ///< 同じ名前のファイルに上書きしてよいか聞いている
        choose_set  ///< 読み込む組を選んでいる
    };

    /// 確認に並べる変更。before は、確認を出したときの機体の値。
    struct Change {
        const ParamDef* def;
        std::optional<float> before;
        float after;
    };

    explicit ParamPage(std::filesystem::path sets_folder) : folder_(std::move(sets_folder)) {}

    /// 1コマに1回呼ぶ。届いた返事で、送った変更を片づける。
    void update(const LinkState& link, bool side_by_side, double now_ms);

    /// キーが押された。機体へ送るものがあれば返す。
    std::vector<LinkRequest> on_key(const ftxui::Event& key, const LinkState& link, std::time_t now);

    /// コントローラーの操作。欄を選ぶ・増減する・行を送る・確認を出して送る（確認を飛ばして送ることはない）。
    /// 機体へ送るものがあれば返す。
    std::vector<LinkRequest> on_pad(PadAction action, const LinkState& link, double now_ms);

    /// すべてのキーをこの画面が受けるか（入力・確認・一覧の間は、1/2/3 などを画面の操作にしない）。
    bool takes_all_keys() const { return mode_ != Mode::browse; }

    // ---- 描くために見せるもの ----
    Mode mode() const { return mode_; }
    bool side_by_side() const { return side_by_side_; }
    const ParamDef& selected() const { return *find_param(cursor_.id()); }
    const ParamEdits& edits() const { return edits_; }
    const TextInput& input() const { return input_; }
    const std::vector<Change>& confirming() const { return confirming_; }
    const std::vector<std::string>& set_names() const { return set_names_; }
    std::size_t list_row() const { return list_row_; }  ///< 確認と一覧で、見えるようにする行
    const TonedText& notice() const { return notice_; }

private:
    using Requests = std::vector<LinkRequest>;

    Requests on_browse_key(const ftxui::Event& key, const LinkState& link, std::time_t now);
    Requests on_command_key(char key, const LinkState& link, std::time_t now);
    void on_input_key(const ftxui::Event& key, const LinkState& link);
    Requests on_confirm_key(const ftxui::Event& key, const LinkState& link);
    void on_save_name_key(const ftxui::Event& key, const LinkState& link, std::time_t now);
    void on_overwrite_key(const ftxui::Event& key, const LinkState& link, std::time_t now);
    void on_choose_key(const ftxui::Event& key, const LinkState& link);

    void on_browse_pad(PadAction action, const LinkState& link);
    Requests on_confirm_pad(PadAction action, const LinkState& link, double now_ms);
    void scroll_by_pad(PadAction action, std::size_t rows);

    void clear_notice();
    bool changeable(const LinkState& link);
    void step(int direction, const LinkState& link);
    void begin_input(const LinkState& link);
    void begin_confirm(const LinkState& link);
    Requests send(const LinkState& link);
    Requests reload(const LinkState& link);
    void begin_save(std::time_t now);
    void save(const LinkState& link, std::time_t now);
    void begin_choose();
    void load(const LinkState& link);
    void move_list(const ftxui::Event& key, std::size_t size);
    void say(Tone tone, std::string text) { notice_ = {std::move(text), tone}; }

    ParamSetFolder folder_;
    ParamCursor cursor_;
    ParamEdits edits_;
    TextInput input_;
    Mode mode_ = Mode::browse;
    bool side_by_side_ = true;
    std::vector<Change> confirming_;
    std::optional<double> confirm_shown_ms_;  ///< 確認が画面に出た時刻。まだ出ていなければ無い
    std::vector<std::string> set_names_;
    std::size_t list_row_ = 0;
    TonedText notice_;  ///< 最後の操作の結果か、できない理由。次のキーで消える
    bool notice_is_blocker_ = false;  ///< notice_ が「変更できません」か。変えられるようになったら消す
};

/// 通信係から届いた項目の様子。まだ届いていなければ空の表。
const ParamEntries& entries_of(const LinkState& link);
