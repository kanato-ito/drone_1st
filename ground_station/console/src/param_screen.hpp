#pragma once

#include <ftxui/dom/elements.hpp>

#include "param_page.hpp"

/// Params の画面を描く。判断は param_page.cpp と param_edits.cpp にある。

/// PID の表を左右に並べるのに要る幅
inline constexpr int kSideBySideColumns = 76;

ftxui::Element param_screen(const ParamPage& page, const LinkState& link);

/// 今の状態で使えるキーの説明
std::string param_keys(const ParamPage& page, const LinkState& link);
