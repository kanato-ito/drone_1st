#pragma once

#include <ftxui/component/event.hpp>
#include <string>

/// 1行の文字の入力。終わりに足すか、終わりから消すだけ。
///
/// 始めは全体を選んだ状態で、文字を打つと丸ごと入れ替わる。Backspace や → なら、元の文字を残して直せる。
class TextInput {
public:
    void begin(const std::string& text) {
        text_ = text;
        selected_ = !text.empty();
    }

    const std::string& text() const { return text_; }
    bool selected() const { return selected_; }

    /// 文字か Backspace なら使って true。ほかのキーは何もせず false。
    bool on_event(const ftxui::Event& event) {
        if (event == ftxui::Event::Backspace) {
            remove_last();
        } else if (event == ftxui::Event::ArrowRight) {
            selected_ = false;
        } else if (event.is_character() && is_printable(event.character())) {
            if (selected_) text_.clear();
            text_ += event.character();
        } else {
            return false;
        }
        selected_ = false;
        return true;
    }

private:
    static bool is_printable(const std::string& c) {
        const auto first = static_cast<unsigned char>(c.empty() ? 0 : c.front());
        return first >= 0x20 && first != 0x7f;
    }

    /// UTF-8 の1文字を消す。2バイト目からは 10xxxxxx の形なので、そうでないところまで戻る。
    void remove_last() {
        while (!text_.empty()) {
            const auto last = static_cast<unsigned char>(text_.back());
            text_.pop_back();
            if ((last & 0xC0) != 0x80) return;
        }
    }

    std::string text_;
    bool selected_ = false;
};
