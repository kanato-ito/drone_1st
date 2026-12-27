#pragma once

#include <ftxui/component/event.hpp>
#include <optional>
#include <string>

#include "flight_view.hpp"
#include "text_input.hpp"

/// Settings の画面の動き：機体の IP を変える。描くのは settings_screen.cpp。
class SettingsPage {
public:
    /// キーが押された。新しい IP に決まったら返す（空の文字は「何も送らない」）。
    std::optional<std::string> on_key(const ftxui::Event& key, const LinkState& link, const std::string& current);

    bool takes_all_keys() const { return editing_; }
    bool editing() const { return editing_; }
    const TextInput& input() const { return input_; }
    const TonedText& notice() const { return notice_; }
    void say(Tone tone, std::string text) { notice_ = {std::move(text), tone}; }

private:
    bool changeable(const LinkState& link);
    std::optional<std::string> apply(const std::string& host, const LinkState& link);

    TextInput input_;
    bool editing_ = false;
    TonedText notice_;  ///< 最後の操作の結果か、できない理由。次のキーで消える
};
