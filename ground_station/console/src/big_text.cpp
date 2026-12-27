#include "big_text.hpp"

namespace {

using Glyph = std::array<const char*, 3>;

/// 1文字の形。「.」のほかは、どれも横3文字ぶん。
Glyph glyph(char c) {
    switch (c) {
        case '0': return {"█▀█",
                          "█ █",
                          "▀▀▀"};
        case '1': return {"▀█ ",
                          " █ ",
                          "▀▀▀"};
        case '2': return {"▀▀█",
                          "█▀▀",
                          "▀▀▀"};
        case '3': return {"▀▀█",
                          " ▀█",
                          "▀▀▀"};
        case '4': return {"█ █",
                          "▀▀█",
                          "  ▀"};
        case '5': return {"█▀▀",
                          "▀▀█",
                          "▀▀▀"};
        case '6': return {"█▀▀",
                          "█▀█",
                          "▀▀▀"};
        case '7': return {"▀▀█",
                          "  █",
                          "  ▀"};
        case '8': return {"█▀█",
                          "█▀█",
                          "▀▀▀"};
        case '9': return {"█▀█",
                          "▀▀█",
                          "▀▀▀"};
        case '.': return {" ",
                          " ",
                          "▀"};
        case '%': return {"▀ █",
                          "▄▀ ",
                          "▀ ▀"};
        case '-': return {"   ",
                          "▀▀▀",
                          "   "};
        case 'V': return {"█ █",
                          "█ █",
                          " ▀ "};
        default: return {"   ", "   ", "   "};
    }
}

}  // namespace

std::array<std::string, 3> big_text(std::string_view text) {
    std::array<std::string, 3> lines;
    for (const char c : text) {
        const Glyph shape = glyph(c);
        for (std::size_t row = 0; row < lines.size(); ++row) {
            if (!lines[row].empty()) lines[row] += ' ';  // 字と字の間
            lines[row] += shape[row];
        }
    }
    return lines;
}
