#include "helper_process.hpp"

#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <csignal>
#include <string>
#include <system_error>
#include <thread>

#include "clock.hpp"

extern char** environ;

namespace {

/// posix_spawn に渡す設定。使い終わったら片づける。
struct SpawnSettings {
    posix_spawnattr_t attributes{};
    posix_spawn_file_actions_t files{};

    SpawnSettings() {
        posix_spawnattr_init(&attributes);
        posix_spawn_file_actions_init(&files);
    }
    ~SpawnSettings() {
        posix_spawnattr_destroy(&attributes);
        posix_spawn_file_actions_destroy(&files);
    }
    SpawnSettings(const SpawnSettings&) = delete;
    SpawnSettings& operator=(const SpawnSettings&) = delete;
};

}  // namespace

void HelperProcess::start(const std::filesystem::path& program, const std::filesystem::path& log) {
    if (running()) return;
    std::filesystem::create_directories(log.parent_path());
    std::filesystem::remove(log);

    SpawnSettings settings;
    // 新しいセッションにし、下で決めたもの以外のファイルは引き継がない
    posix_spawnattr_setflags(&settings.attributes, POSIX_SPAWN_SETSID | POSIX_SPAWN_CLOEXEC_DEFAULT);
    posix_spawn_file_actions_addopen(&settings.files, STDIN_FILENO, "/dev/null", O_RDONLY, 0);
    posix_spawn_file_actions_addopen(&settings.files, STDOUT_FILENO, log.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    posix_spawn_file_actions_adddup2(&settings.files, STDOUT_FILENO, STDERR_FILENO);

    std::string name = program.string();
    char* arguments[] = {name.data(), nullptr};
    const int error = posix_spawn(&pid_, name.c_str(), &settings.files, &settings.attributes, arguments, environ);
    if (error != 0) {
        pid_ = 0;
        throw std::system_error(error, std::generic_category(), "通信係を起動できません");
    }
}

bool HelperProcess::running() {
    if (pid_ != 0 && waitpid(pid_, nullptr, WNOHANG) != 0) pid_ = 0;
    return pid_ != 0;
}

void HelperProcess::stop(double wait_ms) {
    const double deadline = now_ms() + wait_ms;
    while (running() && now_ms() < deadline) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (!running()) return;
    kill(pid_, SIGTERM);
    waitpid(pid_, nullptr, 0);
    pid_ = 0;
}
