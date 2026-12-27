#pragma once

#include <ftxui/dom/elements.hpp>
#include <ftxui/screen/box.hpp>

#include "flight_view.hpp"
#include "image_sender.hpp"
#include "layout.hpp"
#include "link_client.hpp"

/// 数字キーで切り替える画面
enum class Page { flight = 1, params = 2, settings = 3 };

/// 画面を組み立てるのに要るもの。
struct ScreenState {
    Page page = Page::flight;
    bool splash = false;       ///< 起動してすぐの、大きなロゴ。ほかの行は出さない
    bool details = false;      ///< 細かい数字を出す
    bool asking_quit = false;  ///< 「もう一度 Ctrl+C で終わります」と出す
    bool too_small = false;    ///< 窓が小さくて、絵の場所が足りない
    Layout layout;
    FlightView view;

    bool shows_instruments() const { return page == Page::flight && !splash && layout.instruments; }
};

/// 文字の画面を組み立てる。絵の場所は空けておき、実際に置かれた位置を image_box に入れる。
ftxui::Element build_screen(const ScreenState& state, const LinkState& link, const ImageCounts& images,
                            ftxui::Box& image_box);
