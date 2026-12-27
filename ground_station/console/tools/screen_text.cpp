// 文字の画面を、色なしの文字だけで書き出す。
//   screen_text 列 行 状態.json [details]
#include "screen_text.hpp"

#include <iostream>

#include "sample_state.hpp"

int main(int argc, char** argv) {
    if (argc != 4 && argc != 5) {
        std::cerr << "Usage: screen_text COLUMNS ROWS STATUS.json [details]\n";
        return 2;
    }
    const int columns = std::stoi(argv[1]), rows = std::stoi(argv[2]);
    const LinkState link = read_sample_state(argv[3]);
    const ScreenState state = make_screen_state(columns, rows, link, argc == 5);
    for (const std::string& line : screen_text(columns, rows, state, link)) std::cout << line << "\n";
    return 0;
}
