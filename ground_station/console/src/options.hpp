#pragma once

#include <optional>
#include <string>
#include <vector>

/// 起動のときに渡す設定。
struct Options {
    std::optional<std::string> drone_host;  ///< 機体の IP。渡すと覚える
    std::optional<std::string> helper;      ///< 通信係（GSLink）の場所。無ければ自分で探す
};

inline constexpr const char* kUsage = "Usage: drone_console [--drone 192.168.1.50] [--link PATH/GSLink]";

/// 引数を読む。読めない引数があれば空を返す。
std::optional<Options> parse_options(const std::vector<std::string>& arguments);
