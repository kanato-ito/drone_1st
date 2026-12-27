#include "files.hpp"

#include <mach-o/dyld.h>
#include <pwd.h>
#include <unistd.h>

#include <array>
#include <cstdlib>
#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <vector>

#include "udp_socket.hpp"

namespace fs = std::filesystem;
using nlohmann::json;

namespace {

constexpr const char* kDefaultHost = "127.0.0.1";
constexpr const char* kHostKey = "drone_host";

fs::path home() {
    if (const char* path = std::getenv("HOME")) return path;
    const passwd* user = getpwuid(getuid());
    if (user == nullptr) throw std::runtime_error("ホームフォルダが分かりません");
    return user->pw_dir;
}

/// 読めなければ空の表
json read_settings(const fs::path& file) {
    std::ifstream in(file);
    json settings = json::parse(in, nullptr, false);  // false：壊れていても例外を出さない
    return settings.is_object() ? settings : json::object();
}

}  // namespace

fs::path settings_path() { return home() / "Library/Application Support/drone_console/settings.json"; }

fs::path helper_log_path() { return home() / "Library/Logs/drone_console/gslink.log"; }

fs::path param_sets_path() { return home() / "Documents/drone_params"; }

fs::path flight_logs_path() { return home() / "Documents/drone_logs"; }

std::string short_path(const std::string& path) {
    const std::string start = home().string() + "/";
    return path.starts_with(start) ? "~/" + path.substr(start.size()) : path;
}

std::string load_drone_host(const fs::path& file) {
    const json settings = read_settings(file);
    const auto found = settings.find(kHostKey);
    if (found == settings.end() || !found->is_string()) return kDefaultHost;
    const auto host = found->get<std::string>();
    return host.empty() || is_ipv4(host) ? host : kDefaultHost;
}

void save_drone_host(const fs::path& file, const std::string& host) {
    json settings = read_settings(file);  // ほかの項目は残す
    settings[kHostKey] = host;
    fs::create_directories(file.parent_path());
    std::ofstream out(file);
    out << settings.dump(2) << std::endl;
    if (!out) throw std::runtime_error("設定を書けません：" + file.string());
}

std::optional<fs::path> find_helper(const fs::path& start) {
    for (fs::path folder = start;; folder = folder.parent_path()) {
        std::optional<fs::path> newest;
        for (const char* kind : {"debug", "release"}) {
            const fs::path file = folder / ".build" / kind / "GSLink";
            std::error_code error;
            if (!fs::is_regular_file(file, error)) continue;
            if (!newest || fs::last_write_time(file) > fs::last_write_time(*newest)) newest = file;
        }
        if (newest) return newest;
        if (folder == folder.parent_path()) return std::nullopt;  // 一番上まで来た
    }
}

fs::path executable_folder() {
    std::uint32_t size = 0;
    _NSGetExecutablePath(nullptr, &size);  // 要る長さが size に入る
    std::vector<char> path(size + 1);
    if (_NSGetExecutablePath(path.data(), &size) != 0) throw std::runtime_error("自分の場所が分かりません");
    return fs::canonical(path.data()).parent_path();
}
