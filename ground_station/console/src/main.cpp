// 操縦アプリの画面（Ghostty の中で動くコンソールアプリ）。
//   drone_console [--drone 機体の IP] [--link GSLink の場所]
// ここでは、始める前の準備と、始められないときの説明だけを行う。画面の動きは app.cpp。
#include <unistd.h>

#include <iostream>
#include <memory>
#include <system_error>

#include "app.hpp"
#include "files.hpp"
#include "options.hpp"

namespace {

constexpr const char* kHelperNotFound =
    "通信係（GSLink）が見つかりません。ground_station のフォルダで swift build を実行してください。\n"
    "別の場所にあるときは --link で渡してください\n";

/// 機体の IP を決める。--drone で渡されたら覚え、無ければ覚えているものを使う。
std::string choose_drone_host(const Options& options) {
    if (!options.drone_host) return load_drone_host(settings_path());
    save_drone_host(settings_path(), *options.drone_host);
    return *options.drone_host;
}

/// 通信係の場所を決める。見つからなくても、すでに動いていればつながれるので、そのときは空のまま返す。
std::optional<std::filesystem::path> choose_helper(const Options& options) {
    if (options.helper) {
        if (access(options.helper->c_str(), X_OK) == 0) return options.helper;
        return std::nullopt;
    }
    if (auto found = find_helper(executable_folder())) return found;
    if (UdpSocket::port_in_use(LinkClient::kHelperPort)) return std::filesystem::path();
    return std::nullopt;
}

int run(const Options& options) {
    const auto helper = choose_helper(options);
    if (!helper) {
        std::cerr << kHelperNotFound;
        return 1;
    }
    std::unique_ptr<LinkClient> link;
    try {
        link = std::make_unique<LinkClient>(*helper, helper_log_path(), choose_drone_host(options));
    } catch (const std::system_error& e) {
        if (e.code() != std::errc::address_in_use) throw;
        std::cerr << "画面がもう1つ開いています。先にそちらを終わらせてください\n";
        return 1;
    }
    ConsoleApp(*link).run();
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    const auto options = parse_options({argv + 1, argv + argc});
    if (!options) {
        std::cerr << kUsage << "\n";
        return 2;
    }
    if (!isatty(STDIN_FILENO) || !isatty(STDOUT_FILENO)) {
        std::cerr << "ターミナルの中で動かしてください\n";
        return 1;
    }
    try {
        return run(*options);
    } catch (const std::exception& e) {
        std::cerr << "続けられなくなりました：" << e.what() << "\n";
        return 1;
    }
}
