#pragma once

#include <ftxui/dom/elements.hpp>
#include <ftxui/screen/color.hpp>
#include <string>

#include "flight_view.hpp"

/// 文字の画面で使う色。
namespace theme {

inline const ftxui::Color kBright = ftxui::Color::RGB(230, 230, 240);
inline const ftxui::Color kGreen = ftxui::Color::RGB(48, 209, 88);
inline const ftxui::Color kGray = ftxui::Color::RGB(142, 142, 147);
inline const ftxui::Color kOrange = ftxui::Color::RGB(255, 159, 10);
inline const ftxui::Color kYellow = ftxui::Color::RGB(255, 214, 10);
inline const ftxui::Color kRed = ftxui::Color::RGB(255, 69, 58);
inline const ftxui::Color kPurple = ftxui::Color::RGB(191, 90, 242);
inline const ftxui::Color kGroove = ftxui::Color::RGB(48, 48, 60);     ///< バーの背景の溝
inline const ftxui::Color kLocked = ftxui::Color::RGB(112, 112, 122);  ///< 今変えられない欄の文字

// 入力欄の背景
inline const ftxui::Color kField = ftxui::Color::RGB(68, 68, 102);             ///< 今変えられる欄
inline const ftxui::Color kSelected = ftxui::Color::RGB(255, 95, 175);         ///< 選んでいる欄（見出しと同じ桃色）
inline const ftxui::Color kSelectedLocked = ftxui::Color::RGB(142, 142, 147);  ///< 選んでいるが、今は変えられない欄
inline const ftxui::Color kTyping = ftxui::Color::RGB(255, 255, 255);          ///< 入力中の欄
inline const ftxui::Color kEstopRed = ftxui::Color::RGB(200, 30, 30);  ///< 非常停止の行の背景

inline ftxui::Color color_of(Tone tone) {
    switch (tone) {
        case Tone::dim: return kGray;
        case Tone::normal: return kBright;
        case Tone::good: return kGreen;
        case Tone::warning: return kOrange;
        case Tone::danger: return kRed;
        case Tone::takeover: return kPurple;
    }
    return kBright;
}

inline ftxui::Element colored(const std::string& t, const ftxui::Color& c) { return ftxui::text(t) | ftxui::color(c); }
inline ftxui::Element toned(const TonedText& t) { return colored(t.text, color_of(t.tone)); }
inline ftxui::Element heading(const std::string& t) {
    return colored(t, ftxui::Color::Palette256(205)) | ftxui::bold;
}
inline ftxui::Element label(const std::string& t) { return colored(t, ftxui::Color::Palette256(244)); }
inline ftxui::Element value(const std::string& t) { return colored(t, ftxui::Color::Palette256(252)); }
inline ftxui::Element dim_text(const std::string& t) { return colored(t, ftxui::Color::Palette256(60)); }

}  // namespace theme
