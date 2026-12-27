#pragma once

#include <sys/types.h>

#include <filesystem>

/// このアプリが起動した通信係（GSLink）のプロセス。
///
/// 別のセッションで動かすので、ターミナルの Ctrl+C や、ウィンドウを閉じたときの合図は直接届かない。
class HelperProcess {
public:
    HelperProcess() = default;
    /// 残っていれば止める
    ~HelperProcess() { stop(0); }
    HelperProcess(const HelperProcess&) = delete;
    HelperProcess& operator=(const HelperProcess&) = delete;

    /// 起動する。出力は log に書く（前のものは消す）。起動できなければ std::system_error を投げる。
    void start(const std::filesystem::path& program, const std::filesystem::path& log);

    /// まだ動いているか。自分が起動していなければ false。
    bool running();

    /// 自分で終わるのを wait_ms まで待ち、まだ動いていれば止める。
    void stop(double wait_ms);

private:
    pid_t pid_ = 0;  ///< 0 は、起動していない・もう終わった
};
