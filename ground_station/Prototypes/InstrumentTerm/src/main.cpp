// 試作：計器の絵をターミナルの中で動かし、なめらかさと CPU の負荷を測る（C++ 版）。
//   InstrumentTerm [--fps 30] [--seconds 20] [--report ファイル]
// キー：q・Ctrl+C 終わる、+ / - 速さ、空白 一時停止
//
// スレッドは1つだけ。1コマごとに「入力を読む → 文字を描く → 絵を送る」を順に行うので、
// FTXUI の出力と画像の命令が途中で混ざることはない。
#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <fstream>
#include <ftxui/component/app.hpp>
#include <ftxui/component/component.hpp>
#include <ftxui/component/loop.hpp>
#include <iostream>
#include <stdexcept>
#include <thread>

#include "fake_flight.hpp"
#include "image_sender.hpp"
#include "options.hpp"
#include "screen.hpp"
#include "stats.hpp"

namespace {

/// 画面を1つにまとめて見せる（同期更新）。始めから終わりまでの間は、途中の様子が出ない。
class SynchronizedUpdate {
public:
    SynchronizedUpdate() { std::cout << "\x1b[?2026h"; }
    ~SynchronizedUpdate() { std::cout << "\x1b[?2026l" << std::flush; }
    SynchronizedUpdate(const SynchronizedUpdate&) = delete;
    SynchronizedUpdate& operator=(const SynchronizedUpdate&) = delete;
};

class Demo {
public:
    explicit Demo(const Options& options)
        : options_(options), app_(ftxui::App::FullscreenAlternateScreen()) {}

    /// 終わるまで動かし、終わった理由と結果を返す。
    std::string run();

private:
    bool on_event(const ftxui::Event& event);
    void change_fps(int difference);
    void tick(ftxui::Loop& loop);
    void send_image();
    void wait_until(double deadline_ms);
    void quit(const std::string& reason);

    Options options_;
    ftxui::App app_;
    ImageSender images_;
    Stats stats_;
    ScreenState state_;
    ftxui::Box image_box_;
    double clock_ = 0;  ///< にせの姿勢の時刻 [秒]。一時停止の間は進まない
    double last_tick_ms_ = 0;
    double last_shown_ms_ = 0;
    std::string reason_ = "終わりの合図を受けました";  // SIGTERM などは FTXUI が受けて終わらせる
};

std::string Demo::run() {
    // Ctrl+C はふつうのキーとして自分で受ける。Ctrl+Z で止めると絵が残るので、受けて捨てる
    app_.ForceHandleCtrlC(false);
    app_.ForceHandleCtrlZ(false);
    app_.TrackMouse(false);
    auto view = ftxui::Renderer([this] { return build_screen(state_, stats_, image_box_); });
    view |= ftxui::CatchEvent([this](const ftxui::Event& event) { return on_event(event); });

    // Loop ができると端末が切り替わり、壊れると元に戻る
    ftxui::Loop loop(&app_, view);
    images_.start();
    stats_ = Stats();
    double next = now_ms();
    last_tick_ms_ = next;
    while (!loop.HasQuitted()) {
        tick(loop);
        next = std::max(next + 1000.0 / options_.fps, now_ms());  // 遅れたら、取り戻そうとせず今から数え直す
        wait_until(next);
    }
    images_.stop();  // 別画面にいるうちに消す

    const std::string result = reason_ + "\n" + stats_.report(options_.fps);
    // 合図で終わるときは、Loop が壊れたところでプロセスも終わる。その前にファイルへ書く
    if (options_.report) std::ofstream(*options_.report) << result;
    return result;
}

/// 1コマ。
void Demo::tick(ftxui::Loop& loop) {
    const double now = now_ms();
    if (!state_.paused) clock_ += (now - last_tick_ms_) / 1000;
    last_tick_ms_ = now;
    if (options_.seconds && stats_.elapsed_seconds() > *options_.seconds) quit("Measurement finished");

    state_.flight = fake_flight(clock_);
    state_.terminal = TerminalSize::now();
    state_.image = choose_image_size(state_.terminal);
    state_.fps = options_.fps;

    const SynchronizedUpdate update;
    app_.PostEvent(ftxui::Event::Custom);  // 描き直しの合図。これが無いと FTXUI は描かない
    loop.RunOnce();                        // 届いた入力を on_event に渡し、文字を描く
    if (!loop.HasQuitted()) send_image();
}

/// FTXUI が決めた場所に絵を送る。文字のあとに送るので、文字に上書きされても必ず戻る。
void Demo::send_image() {
    const int columns = image_box_.x_max - image_box_.x_min + 1;
    const int rows = image_box_.y_max - image_box_.y_min + 1;
    state_.too_small = columns < state_.image.columns || rows < state_.image.rows;
    if (state_.too_small) {
        images_.clear();
        return;
    }
    if (images_.check_support() == ImageSender::Support::none) {
        throw std::runtime_error("画像の問い合わせに返事がありません。Ghostty で試してください");
    }
    const kitty::Placement place{image_box_.x_min, image_box_.y_min, columns, rows};
    if (!images_.send(state_.flight, state_.image.width_px, place, stats_)) return;
    const double shown = now_ms();
    if (last_shown_ms_ > 0) stats_.interval.add(shown - last_shown_ms_);
    last_shown_ms_ = shown;
}

/// FTXUI から届いたイベント。使ったら true。
bool Demo::on_event(const ftxui::Event& event) {
    if (images_.on_event(event, stats_)) return true;  // 画像の返事。キーとして扱わない
    if (event == ftxui::Event::Character('q') || event == ftxui::Event::CtrlC) {
        quit("Finished");
    } else if (event == ftxui::Event::Character(' ')) {
        state_.paused = !state_.paused;
    } else if (event == ftxui::Event::Character('+') || event == ftxui::Event::Character('=')) {
        change_fps(+10);
    } else if (event == ftxui::Event::Character('-')) {
        change_fps(-10);
    } else {
        return false;
    }
    return true;
}

/// 速さを変えて、測り直す。
void Demo::change_fps(int difference) {
    options_.fps = std::clamp(options_.fps + difference, 10, 120);
    stats_ = Stats();
    last_shown_ms_ = 0;
}

void Demo::quit(const std::string& reason) {
    reason_ = reason;
    app_.Exit();
}

/// 次のコマまで待つ。その間に何か届いたら時刻を覚える（返事までの時間を測るため）。読むのは次のコマ。
void Demo::wait_until(double deadline_ms) {
    pollfd input{STDIN_FILENO, POLLIN, 0};
    const int timeout_ms = static_cast<int>(std::max(0.0, deadline_ms - now_ms()));
    if (poll(&input, 1, timeout_ms) > 0) {
        if (input.revents & POLLHUP) return quit("ターミナルが閉じました");
        images_.input_arrived(now_ms());
    }
    const double rest_ms = deadline_ms - now_ms();
    if (rest_ms > 0) std::this_thread::sleep_for(std::chrono::duration<double, std::milli>(rest_ms));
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
        std::cout << Demo(*options).run();
    } catch (const std::exception& e) {
        std::cerr << "続けられなくなりました：" << e.what() << "\n";
        return 1;
    }
    return 0;
}
