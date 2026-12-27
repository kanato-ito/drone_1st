#pragma once

#include <ftxui/dom/elements.hpp>
#include <ftxui/screen/box.hpp>

#include "fake_flight.hpp"
#include "stats.hpp"

/// 端末の大きさ。画素が分からない端末では、1文字を 8×16 画素とみなす。
struct TerminalSize {
    int columns = 80;
    int rows = 24;
    double cell_width = 8;
    double cell_height = 16;

    static TerminalSize now();
};

/// 計器の絵の大きさ。
struct ImageSize {
    int columns = 0;
    int rows = 0;
    int width_px = 0;
};

/// 端末に合わせて、絵の大きさを決める。
ImageSize choose_image_size(const TerminalSize& terminal);

/// 画面に出す中身。
struct ScreenState {
    TerminalSize terminal;
    FlightData flight;
    ImageSize image;
    int fps = 0;
    bool paused = false;
    bool too_small = false;  ///< ウィンドウが小さくて、絵の場所が足りない
};

/// 文字の部分を組み立てる。絵の場所は空けておき、実際に置かれた位置を image_box に入れる。
ftxui::Element build_screen(const ScreenState& state, const Stats& stats, ftxui::Box& image_box);
