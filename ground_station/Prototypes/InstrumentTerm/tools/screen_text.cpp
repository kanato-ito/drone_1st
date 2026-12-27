// 文字の画面を、色なしの文字だけで書き出す。
//   screen_text 列 行 秒
#include "screen_text.hpp"

#include <iostream>

int main(int argc, char** argv) {
    if (argc != 4) {
        std::cerr << "Usage: screen_text COLUMNS ROWS TIME\n";
        return 2;
    }
    const ScreenState state = make_screen_state(std::stoi(argv[1]), std::stoi(argv[2]), std::stod(argv[3]));
    for (const std::string& line : screen_text(state)) std::cout << line << "\n";
    return 0;
}
