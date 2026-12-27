#pragma once

#include <filesystem>
#include <optional>
#include <string>

/// このアプリが使うファイルの場所と、設定の読み書き。

/// ~/Library/Application Support/drone_console/settings.json
std::filesystem::path settings_path();

/// ~/Library/Logs/drone_console/gslink.log（通信係の出力。起動のたびに作り直す）
std::filesystem::path helper_log_path();

/// 覚えておいた機体の IP。まだ無い・読めないときは、にせの機体の 127.0.0.1。
std::string load_drone_host(const std::filesystem::path& file);

/// 機体の IP を覚える。書けなければ std::runtime_error を投げる。
void save_drone_host(const std::filesystem::path& file, const std::string& host);

/// 通信係（GSLink）を探す。start から上のフォルダへ順に、.build/debug と .build/release を見て、新しいほうを返す。
std::optional<std::filesystem::path> find_helper(const std::filesystem::path& start);

/// このアプリの実行ファイルがあるフォルダ
std::filesystem::path executable_folder();
