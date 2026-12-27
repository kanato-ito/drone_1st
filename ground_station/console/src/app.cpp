#include "app.hpp"

#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <ctime>
#include <ftxui/component/component.hpp>
#include <iostream>
#include <stdexcept>
#include <thread>

#include "clock.hpp"
#include "param_screen.hpp"

namespace {

constexpr double kFrameMs = 1000.0 / 30;  ///< 1秒に30コマ
constexpr double kTellAUseMs = 100;       ///< A の使い方を伝え直す間隔
constexpr double kHelperAliveS = 1.0;     ///< 通信係の知らせがこれより古ければ、記録のキーは効かない（Swift の画面と同じ）

/// 画面を1つにまとめて見せる（同期更新）。始めから終わりまでの間は、途中の様子が出ない。
class SynchronizedUpdate {
public:
    SynchronizedUpdate() { std::cout << "\x1b[?2026h"; }
    ~SynchronizedUpdate() { std::cout << "\x1b[?2026l" << std::flush; }
    SynchronizedUpdate(const SynchronizedUpdate&) = delete;
    SynchronizedUpdate& operator=(const SynchronizedUpdate&) = delete;
};

/// 抜けるときに、必ず絵と通信係を片づける。
/// 合図（SIGTERM など）で終わるときは、ftxui::Loop が壊れたところでプロセスも終わるので、それより前に済ませる。
class Cleanup {
public:
    Cleanup(ImageSender& images, LinkClient& link) : images_(images), link_(link) {}
    ~Cleanup() {
        images_.stop();
        link_.stop();
    }
    Cleanup(const Cleanup&) = delete;
    Cleanup& operator=(const Cleanup&) = delete;

private:
    ImageSender& images_;
    LinkClient& link_;
};

}  // namespace

void ConsoleApp::run() {
    // Ctrl+C はふつうのキーとして自分で受ける。Ctrl+Z で止めると絵が残るので、受けて捨てる
    app_.ForceHandleCtrlC(false);
    app_.ForceHandleCtrlZ(false);
    app_.TrackMouse(false);
    auto view = ftxui::Renderer([this] { return build_screen(state_, link_.state(), images_.counts(), image_box_); });
    view |= ftxui::CatchEvent([this](const ftxui::Event& event) { return on_event(event); });

    ftxui::Loop loop(&app_, view);  // できると端末が切り替わり、壊れると元に戻る
    const Cleanup cleanup(images_, link_);
    images_.start();
    double next = now_ms();
    state_.boot = Boot(next);
    while (!loop.HasQuitted()) {
        tick(loop);
        next = std::max(next + kFrameMs, now_ms());  // 遅れたら、取り戻そうとせず今から数え直す
        wait_until(next);
    }
}

/// 1コマ。
void ConsoleApp::tick(ftxui::Loop& loop) {
    const double now = now_ms();
    link_.update(now);
    for (const PadAction action : pad_.update(pad_state(link_.state()), now)) {
        for (const LinkRequest& request : state_.on_pad(action, link_.state(), now)) link_.send(request);
    }
    state_.view = make_flight_view(link_.state());
    terminal_ = TerminalSize::now();
    state_.layout = choose_layout(terminal_, state_.details);
    state_.boot_layout = choose_boot_layout(terminal_, static_cast<int>(Preflight::total()));
    state_.params.update(link_.state(), state_.layout.text_columns >= kSideBySideColumns, now);
    state_.drone_host = link_.drone_host();
    state_.boot.update(link_.state(), needs_attention(link_.state(), state_.view), now);
    state_.asking_quit = quit_.asking(now) && may_be_flying(link_.state());

    const SynchronizedUpdate update;
    app_.PostEvent(ftxui::Event::Custom);  // 描き直しの合図。これが無いと FTXUI は描かない
    loop.RunOnce();                        // 届いた入力を on_event に渡し、文字を描く
    tell_a_button_use(now);                // 今のキーで画面が変わったら、すぐに伝える
    if (!loop.HasQuitted()) send_image();
}

/// A を画面で使うかを、変わったときと 0.1 秒ごとに通信係へ伝える（「使う」が途切れると、A はどちらにも効かなくなる）。
void ConsoleApp::tell_a_button_use(double now_ms) {
    const bool on = state_.uses_a_button();
    if (told_a_use_ == on && now_ms - told_a_use_ms_ < kTellAUseMs) return;
    link_.send(request::UseAForScreen{on});
    told_a_use_ = on;
    told_a_use_ms_ = now_ms;
}

/// 絵を送る。文字のあとに送るので、文字に上書きされても必ず戻る。
void ConsoleApp::send_image() {
    if (images_.check_support() == ImageSender::Support::none) {
        throw std::runtime_error("画像の問い合わせに返事がありません。Ghostty で試してください");
    }
    // 切り替わりの行き先の計器が窓に入らないなら、動きは見せずに、ふだんの画面で知らせる
    if (state_.boot.switching() && !instruments_fit()) state_.boot.leave();
    if (state_.boot.showing()) return send_boot_image();
    // 途中で飛ばしたときは、ロゴが次の絵まで残らないように先に消す。最後まで見せたときは、同じ見た目の絵に替えるだけ
    if (boot_image_shown_ && state_.boot.cut_short()) hide_image();
    boot_image_shown_ = false;
    send_instruments();
}

void ConsoleApp::send_boot_image() {
    const bool switching = state_.boot.switching();
    const BootPicture picture =
        boot_picture(terminal_, state_.boot_layout, switching ? std::optional(image_place()) : std::nullopt);
    if (picture.bytes() == 0) return;  // 窓が小さくて、ロゴを出さないとき
    images_.send(picture.width_px, picture.height_px, picture.place, [&](std::span<std::uint8_t> rgba) {
        boot_painter_.paint(picture, state_.boot.frame(), !switching, state_.boot.seconds(), state_.view.telemetry,
                            state_.view.limits, rgba);
    });
    image_shown_ = boot_image_shown_ = true;
}

void ConsoleApp::send_instruments() {
    const bool wanted = state_.shows_instruments();
    state_.too_small = wanted && !instruments_fit();
    if (!wanted || state_.too_small) return hide_image();
    const int width = state_.layout.image.width_px;
    images_.send(width, InstrumentPainter::height_for(width), image_place(), [&](std::span<std::uint8_t> rgba) {
        instruments_.paint(state_.view.telemetry, state_.view.limits, width, rgba);
    });
    image_shown_ = true;
}

/// 計器の絵の場所。FTXUI が実際に置いたところ
kitty::Placement ConsoleApp::image_place() const {
    return {image_box_.x_min, image_box_.y_min, image_box_.x_max - image_box_.x_min + 1,
            image_box_.y_max - image_box_.y_min + 1};
}

bool ConsoleApp::instruments_fit() const {
    const kitty::Placement place = image_place();
    return place.columns >= state_.layout.image.columns && place.rows >= state_.layout.image.rows;
}

void ConsoleApp::hide_image() {
    if (image_shown_) images_.clear();
    image_shown_ = false;
}

/// FTXUI から届いたイベント。使ったら true。
bool ConsoleApp::on_event(const ftxui::Event& event) {
    if (images_.on_event(event)) return true;  // 画像の返事。キーとして扱わない
    if (event == ftxui::Event::Custom) return false;  // 毎コマ送っている描き直しの合図。キーではない
    on_key(event);
    return true;
}

/// 終わるキーは Ctrl+C だけ。q などの1文字のキーでは、押し間違えて終わることがあるため。
/// Ctrl+C はいつでも効く。文字の入力や確認の間は、ほかのキーをすべてその画面に渡す。
void ConsoleApp::on_key(const ftxui::Event& event) {
    if (event == ftxui::Event::CtrlC) {
        if (quit_.press(now_ms(), may_be_flying(link_.state()))) app_.Exit();
    } else if (state_.on_boot_key(event)) {
        return;
    } else if (state_.page_takes_all_keys() || !on_global_key(event)) {
        on_page_key(event);
    }
}

/// どの画面でも同じ動きをするキー。使ったら true。
bool ConsoleApp::on_global_key(const ftxui::Event& event) {
    if (event == ftxui::Event::Character('1')) {
        state_.page = Page::flight;
    } else if (event == ftxui::Event::Character('2')) {
        state_.page = Page::params;
    } else if (event == ftxui::Event::Character('3')) {
        state_.page = Page::settings;
    } else if (event == ftxui::Event::Character('d') && state_.page == Page::flight) {
        state_.details = !state_.details;
    } else if (event == ftxui::Event::Character('r')) {
        toggle_recording();
    } else if (event == ftxui::Event::Character('c')) {
        const auto& status = link_.state().status;
        if (status && status->estop_latched) link_.send(request::ClearEstop{});
    } else {
        return false;
    }
    return true;
}

/// 今の画面だけのキー
void ConsoleApp::on_page_key(const ftxui::Event& event) {
    if (state_.page == Page::params) {
        for (const LinkRequest& request : state_.params.on_key(event, link_.state(), std::time(nullptr))) {
            link_.send(request);
        }
    } else if (state_.page == Page::settings) {
        if (const auto host = state_.settings.on_key(event, link_.state(), link_.drone_host())) set_drone_host(*host);
    }
}

/// 機体の IP を変えて、次の起動のために覚える。覚えられなくても、今回は新しい IP を使う。
void ConsoleApp::set_drone_host(const std::string& host) {
    link_.set_drone_host(host);
    try {
        save_drone_host(settings_path(), host);
        state_.settings.say(Tone::good, "applied");
    } catch (const std::exception& e) {
        state_.settings.say(Tone::danger, std::string("今回だけ使います。") + e.what());
    }
}

void ConsoleApp::toggle_recording() {
    const LinkState& link = link_.state();
    if (!link.status || link.status_age_s.value_or(kHelperAliveS) >= kHelperAliveS) return;
    if (link.status->recording.active) {
        link_.send(request::StopRecording{});
    } else {
        link_.send(request::StartRecording{});
    }
}

/// 次のコマまで待つ。端末が閉じたら終わる。
void ConsoleApp::wait_until(double deadline_ms) {
    pollfd input{STDIN_FILENO, POLLIN, 0};
    const int timeout_ms = static_cast<int>(std::max(0.0, deadline_ms - now_ms()));
    if (poll(&input, 1, timeout_ms) > 0 && (input.revents & POLLHUP) != 0) return app_.Exit();
    const double rest_ms = deadline_ms - now_ms();
    if (rest_ms > 0) std::this_thread::sleep_for(std::chrono::duration<double, std::milli>(rest_ms));
}
