#pragma once

#include <ftxui/dom/elements.hpp>
#include <ftxui/screen/color.hpp>
#include <string>

#include "flight_view.hpp"

/// 文字の画面で使う色。
namespace theme {

// 文字
inline const ftxui::Color kHeading = ftxui::Color::RGB(106, 168, 240);  ///< 見出し、選んでいる画面
inline const ftxui::Color kBright = ftxui::Color::RGB(230, 230, 239);   ///< 機体の状態、大きな数字
inline const ftxui::Color kGray = ftxui::Color::RGB(142, 142, 147);     ///< ふだんの表示灯の値
inline const ftxui::Color kDim = ftxui::Color::RGB(135, 146, 171);      ///< キーの説明、選んでいない画面、まだの点検
inline const ftxui::Color kLabel = ftxui::Color::RGB(128, 128, 128);    ///< モーターの名前など
inline const ftxui::Color kValue = ftxui::Color::RGB(208, 208, 208);    ///< モーターの値など
inline const ftxui::Color kPassed = ftxui::Color::RGB(143, 227, 166);   ///< 点検の ok
inline const ftxui::Color kLocked = ftxui::Color::RGB(112, 112, 122);   ///< 今変えられない欄

// 注意と状態
inline const ftxui::Color kGreen = ftxui::Color::RGB(48, 209, 88);
inline const ftxui::Color kOrange = ftxui::Color::RGB(255, 159, 10);
inline const ftxui::Color kYellow = ftxui::Color::RGB(255, 214, 10);
inline const ftxui::Color kRed = ftxui::Color::RGB(255, 69, 58);
inline const ftxui::Color kPurple = ftxui::Color::RGB(191, 90, 242);

// 背景
inline const ftxui::Color kBackground = ftxui::Color::RGB(41, 44, 51);         ///< 端末の背景。文字を薄くするときに混ぜるだけで、塗らない
inline const ftxui::Color kGroove = ftxui::Color::RGB(48, 48, 59);             ///< バーの溝
inline const ftxui::Color kField = ftxui::Color::RGB(68, 68, 102);             ///< 今変えられる欄
inline const ftxui::Color kSelected = ftxui::Color::RGB(60, 132, 219);         ///< 選んでいる欄（ロゴと同じ青）
inline const ftxui::Color kSelectedLocked = ftxui::Color::RGB(142, 142, 147);  ///< 選んでいるが、今は変えられない欄
inline const ftxui::Color kTyping = ftxui::Color::RGB(255, 255, 255);          ///< 入力中の欄
inline const ftxui::Color kEstopRed = ftxui::Color::RGB(200, 30, 30);          ///< 非常停止の行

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
inline ftxui::Element heading(const std::string& t) { return colored(t, kHeading) | ftxui::bold; }
inline ftxui::Element label(const std::string& t) { return colored(t, kLabel); }
inline ftxui::Element value(const std::string& t) { return colored(t, kValue); }
inline ftxui::Element dim_text(const std::string& t) { return colored(t, kDim); }

}  // namespace theme
