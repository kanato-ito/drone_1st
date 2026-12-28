// 文字の画面を、色なしの文字だけで書き出す。
//   screen_text 列 行 状態.json [details | boot=秒]
// boot=秒 は起動画面で、点検が全部終わってからの時間（負なら起動中）。
#include "screen_text.hpp"

#include <iostream>

#include "sample_boot.hpp"
#include "sample_state.hpp"

int main(int argc, char** argv) {
    if (argc != 4 && argc != 5) {
        std::cerr << "Usage: screen_text COLUMNS ROWS STATUS.json [details | boot=SECONDS]\n";
        return 2;
    }
    const int columns = std::stoi(argv[1]), rows = std::stoi(argv[2]);
    const std::string option = argc == 5 ? argv[4] : "";
    const bool boot = option.starts_with("boot=");
    const LinkState sample = read_sample_state(argv[3]);
    const LinkState link = boot ? ready_link(sample) : sample;
    ScreenState state = make_screen_state(columns, rows, link, option == "details");
    if (boot) state.boot = boot_at(link, std::stod(option.substr(5)));
    for (const std::string& line : screen_text(columns, rows, state, link)) std::cout << line << "\n";
    return 0;
}
