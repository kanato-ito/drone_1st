#pragma once

#include <ftxui/dom/elements.hpp>

#include "settings_page.hpp"

/// Settings の画面を描く。drone_host は、覚えている機体の IP（空なら送らない）。
ftxui::Element settings_screen(const SettingsPage& page, const LinkState& link, const std::string& drone_host);

std::string settings_keys(const SettingsPage& page);
