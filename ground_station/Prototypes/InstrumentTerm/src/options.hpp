#pragma once

#include <optional>
#include <string>
#include <vector>

/// 起動のときに渡す設定。
struct Options {
    int fps = 30;
    std::optional<double> seconds;      ///< この秒数で自動で終わる
    std::optional<std::string> report;  ///< 測った結果を書くファイル
};

inline constexpr const char* kUsage = "Usage: InstrumentTerm [--fps 30] [--seconds 20] [--report FILE]";

/// 引数を読む。読めない引数があれば空を返す。
std::optional<Options> parse_options(const std::vector<std::string>& arguments);
