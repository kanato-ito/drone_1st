#pragma once

#include <ftxui/dom/elements.hpp>

#include "flight_view.hpp"
#include "layout.hpp"
#include "preflight.hpp"

/// 起動画面の文字：状態の行、合格した数、今していること、点検ログ。ロゴの場所は空けておく（絵で出す）。
ftxui::Element boot_text(const Preflight& preflight, const FlightView& view, const BootLayout& layout);

inline constexpr const char* kBootKeys = "Enter: skip | 2: params | 3: settings | Ctrl+C: quit";
