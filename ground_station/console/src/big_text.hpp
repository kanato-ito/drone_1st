#pragma once

#include <array>
#include <string>
#include <string_view>

/// 文字を3行ぶんの高さの大きな字にする。ターミナルは1文字の大きさを変えられないので、四角の文字を並べて作る。
/// 使えるのは数字・空白・「.」「%」「V」「-」だけ。ほかの文字は空白になる。
std::array<std::string, 3> big_text(std::string_view text);
