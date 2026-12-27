#pragma once

#include <ctime>
#include <filesystem>
#include <string>
#include <vector>

#include "param_edits.hpp"

/// Mac に保存する「値の組」。機体は起動のたびに既定値に戻るので、試験台で決めた値をここに残して送り直す。
/// 形は Swift の ParamSet（ParamEdits.swift）と同じ JSON で、どちらで書いたものも、もう片方で読める。
struct ParamSet {
    struct Item {
        std::uint16_t id = 0;
        std::string key;
        float value = 0;
        bool operator==(const Item&) const = default;
    };

    std::string name;
    std::time_t saved_at = 0;
    std::vector<Item> items;
};

/// 今の欄の値で組を作る：書き換えていればその値、なければ機体の今の値。分からない項目は入れない。
ParamSet make_param_set(const std::string& name, std::time_t now, const ParamEdits& edits, const ParamEntries& entries);

std::string write_param_set(const ParamSet& set);

/// 値の組として読めなければ std::runtime_error を投げる（理由は日本語）。
ParamSet read_param_set(const std::string& json);

/// 組の名前に使えない理由。使えるなら空。フォルダの外に書かれないように、/ などを断る。
std::string set_name_problem(const std::string& name);

/// 初めに出す名前。"params-20261227-2215" など
std::string default_set_name(std::time_t now);

/// 組を置くフォルダの読み書き。名前には .json を付けない。
class ParamSetFolder {
public:
    explicit ParamSetFolder(std::filesystem::path folder) : folder_(std::move(folder)) {}

    /// 新しいものから順の名前。フォルダが無ければ空。
    std::vector<std::string> names() const;
    bool exists(const std::string& name) const;

    /// 途中で失敗しても、前のファイルは壊れない。書けなければ std::runtime_error を投げる。
    void save(const ParamSet& set) const;
    ParamSet load(const std::string& name) const;

private:
    std::filesystem::path file(const std::string& name) const { return folder_ / (name + ".json"); }

    std::filesystem::path folder_;
};
