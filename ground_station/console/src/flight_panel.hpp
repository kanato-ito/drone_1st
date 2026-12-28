#pragma once

#include <ftxui/dom/elements.hpp>

#include "boot_timeline.hpp"
#include "flight_view.hpp"
#include "layout.hpp"

/// 計器の右の欄：スロットル、モーター、電圧。値が無いところは「—」にする。
ftxui::Element flight_panel(const FlightView& view, const Layout& layout, const Reveal& reveal = {});
