#include "param_set.hpp"

#include <algorithm>
#include <array>
#include <format>
#include <fstream>
#include <iterator>
#include <nlohmann/json.hpp>
#include <stdexcept>

namespace fs = std::filesystem;
using nlohmann::json;

namespace {

constexpr const char* kFormat = "d1params";
constexpr int kVersion = 1;
constexpr const char* kUtcTime = "%Y-%m-%dT%H:%M:%SZ";
constexpr std::size_t kMaxNameBytes = 200;  ///< Mac のファイル名は 255 バイトまで

std::string time_text(const std::tm& time, const char* format) {
    std::array<char, 64> text{};
    std::strftime(text.data(), text.size(), format, &time);
    return text.data();
}

std::time_t read_time(const std::string& text) {
    std::tm time{};
    const char* end = strptime(text.c_str(), kUtcTime, &time);
    if (end == nullptr || *end != '\0') throw std::runtime_error("日時が読めません");
    return timegm(&time);
}

ParamSet::Item read_item(const json& j) {
    return {.id = j.at("id").get<std::uint16_t>(),
            .key = j.at("key").get<std::string>(),
            .value = static_cast<float>(j.at("value").get<double>())};
}

ParamSet read_checked(const json& j) {
    if (j.at("format") != kFormat) throw std::runtime_error("値の組のファイルではありません");
    if (j.at("version") != kVersion) throw std::runtime_error("知らない版です");
    ParamSet set{.name = j.at("name").get<std::string>(),
                 .saved_at = read_time(j.at("savedAt").get<std::string>()),
                 .items = {}};
    for (const json& item : j.at("items")) set.items.push_back(read_item(item));
    return set;
}

}  // namespace

ParamSet make_param_set(const std::string& name, std::time_t now, const ParamEdits& edits,
                        const ParamEntries& entries) {
    ParamSet set{.name = name, .saved_at = now, .items = {}};
    for (const ParamDef& def : all_params()) {
        if (const auto value = edits.value(def, entries)) set.items.push_back({def.id, def.key, *value});
    }
    return set;
}

std::string write_param_set(const ParamSet& set) {
    json items = json::array();
    for (const ParamSet::Item& item : set.items) {
        items.push_back({{"id", item.id}, {"key", item.key}, {"value", shortest_double(item.value)}});
    }
    const json j = {{"format", kFormat},
                    {"version", kVersion},
                    {"name", set.name},
                    {"savedAt", time_text(*std::gmtime(&set.saved_at), kUtcTime)},
                    {"items", items}};
    return j.dump(2) + "\n";
}

ParamSet read_param_set(const std::string& text) {
    try {
        return read_checked(json::parse(text));
    } catch (const json::exception&) {
        throw std::runtime_error("値の組のファイルとして読めません");  // 項目が無い・型が違う・壊れている
    }
}

std::string set_name_problem(const std::string& name) {
    if (name.empty()) return "名前を入れてください";
    if (name.front() == '.') return "名前の最初に . は使えません";
    if (name.find_first_of("/:\\") != std::string::npos) return "名前に / : \\ は使えません";
    if (std::ranges::any_of(name, [](unsigned char c) { return c < 0x20 || c == 0x7f; })) {
        return "名前に使えない文字があります";
    }
    if (name.size() > kMaxNameBytes) return "名前が長すぎます";
    return "";
}

std::string default_set_name(std::time_t now) { return time_text(*std::localtime(&now), "params-%Y%m%d-%H%M"); }

std::vector<std::string> ParamSetFolder::names() const {
    std::vector<std::pair<fs::file_time_type, std::string>> files;
    std::error_code error;
    for (const auto& item : fs::directory_iterator(folder_, error)) {
        const std::string name = item.path().stem().string();
        if (item.path().extension() != ".json" || !item.is_regular_file(error) || name.starts_with('.')) continue;
        files.emplace_back(item.last_write_time(error), name);
    }
    std::ranges::sort(files, std::greater{});
    std::vector<std::string> names;
    for (auto& [time, name] : files) names.push_back(std::move(name));
    return names;
}

bool ParamSetFolder::exists(const std::string& name) const {
    std::error_code error;
    return fs::exists(file(name), error);
}

void ParamSetFolder::save(const ParamSet& set) const {
    if (const std::string problem = set_name_problem(set.name); !problem.empty()) throw std::runtime_error(problem);
    // 別の名前で書ききってから、名前を付け替える
    const fs::path target = file(set.name), draft = folder_ / ("." + set.name + ".tmp");
    std::error_code error;
    fs::create_directories(folder_, error);
    std::ofstream out(draft, std::ios::trunc);
    out << write_param_set(set);
    out.close();
    if (out) fs::rename(draft, target, error);
    if (out && !error) return;
    std::error_code ignored;
    fs::remove(draft, ignored);
    throw std::runtime_error("保存できません：" + target.string());
}

ParamSet ParamSetFolder::load(const std::string& name) const {
    std::ifstream in(file(name));
    if (!in) throw std::runtime_error("開けません：" + file(name).string());
    return read_param_set({std::istreambuf_iterator<char>(in), {}});
}
