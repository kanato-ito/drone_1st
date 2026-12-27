#pragma once

#include <ftxui/dom/elements.hpp>

#include "flight_view.hpp"
#include "image_sender.hpp"
#include "link_client.hpp"

/// d キーで出し入れする細かい数字：角度と目標、スティックの生の値、送っている旗、通信の様子など。
/// 行の数は kDetailRows - 1（layout.hpp）。
ftxui::Element details(const LinkState& link, const FlightView& view, const ImageCounts& images);
