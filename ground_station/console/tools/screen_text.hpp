#pragma once

#include <ftxui/screen/screen.hpp>
#include <ftxui/screen/string.hpp>
#include <string>
#include <vector>

#include "screen.hpp"

/// 文字の画面を、端末を使わずに文字だけで作る。試験と screen_text で使う。

/// columns × rows の窓に link を出すときの中身。1文字は Ghostty と同じ 16×34 画素とする。
inline ScreenState make_screen_state(int columns, int rows, const LinkState& link, bool details = false) {
    ScreenState state;
    state.details = details;
    const TerminalSize terminal{columns, rows, 16, 34.4};
    state.layout = choose_layout(terminal, details);
    state.boot_layout = choose_boot_layout(terminal, static_cast<int>(Preflight::total()));
    state.view = make_flight_view(link);
    return state;
}

/// 画面の各行。色は付かない。絵の場所は空白になる。
inline std::vector<std::string> screen_text(int columns, int rows, const ScreenState& state, const LinkState& link,
                                            ftxui::Box* image_box = nullptr) {
    ftxui::Box box;
    ftxui::Screen screen(columns, rows);
    ftxui::Render(screen, build_screen(state, link, ImageCounts{}, box));
    if (image_box != nullptr) *image_box = box;
    std::vector<std::string> lines;
    for (int y = 0; y < screen.dimy(); ++y) {
        std::string line;
        for (int x = 0; x < screen.dimx(); ++x) {
            const std::string& cell = screen.at(x, y);
            line += cell.empty() ? " " : cell;  // 何も描いていないマスは空文字になっている
            if (ftxui::string_width(cell) == 2) ++x;  // 全角の字は2マス使う
        }
        lines.push_back(line);
    }
    return lines;
}
