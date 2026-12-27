#pragma once

#include <filesystem>
#include <optional>
#include <string>

/// このアプリが使うファイルの場所と、設定の読み書き。

/// ~/Library/Application Support/drone_console/settings.json
std::filesystem::path settings_path();

/// ~/Library/Logs/drone_console/gslink.log（通信係の出力。起動のたびに作り直す）
std::filesystem::path helper_log_path();

/// ~/Documents/drone_params（パラメータの値の組。前の Swift の画面と同じ場所）
std::filesystem::path param_sets_path();

/// ~/Documents/drone_logs（飛行の記録。書くのは通信係）
std::filesystem::path flight_logs_path();

/// ホームフォルダを ~ に縮める（画面に出すため）。
std::string short_path(const std::string& path);

/// 覚えておいた機体の IP。空（送らない）を覚えていれば空。まだ無い・読めないときは、にせの機体の 127.0.0.1。
std::string load_drone_host(const std::filesystem::path& file);

/// 機体の IP を覚える。書けなければ std::runtime_error を投げる。
void save_drone_host(const std::filesystem::path& file, const std::string& host);

/// 通信係（GSLink）を探す。start から上のフォルダへ順に、.build/debug と .build/release を見て、新しいほうを返す。
std::optional<std::filesystem::path> find_helper(const std::filesystem::path& start);

/// このアプリの実行ファイルがあるフォルダ
std::filesystem::path executable_folder();
