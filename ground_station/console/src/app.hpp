#pragma once

#include <ftxui/component/app.hpp>
#include <ftxui/component/event.hpp>
#include <ftxui/component/loop.hpp>
#include <ftxui/screen/box.hpp>

#include <optional>

#include "boot_painter.hpp"
#include "image_sender.hpp"
#include "instruments.hpp"
#include "link_client.hpp"
#include "pad_input.hpp"
#include "quit_confirmation.hpp"
#include "screen.hpp"

/// 画面を動かす本体。
///
/// スレッドは1つだけ。1コマごとに「通信係の状態を読む → 入力を読む → 文字を描く → 絵を送る」を順に行うので、
/// FTXUI の出力と画像の命令が途中で混ざることはない。
class ConsoleApp {
public:
    explicit ConsoleApp(LinkClient& link) : link_(link), app_(ftxui::App::FullscreenAlternateScreen()) {}

    /// 終わるまで動かす。戻る前に、絵と通信係を片づける。
    void run();

private:
    bool on_event(const ftxui::Event& event);
    void on_key(const ftxui::Event& event);
    bool on_global_key(const ftxui::Event& event);
    void on_page_key(const ftxui::Event& event);
    void set_drone_host(const std::string& host);
    void toggle_recording();
    void tell_a_button_use(double now_ms);
    void tick(ftxui::Loop& loop);
    void send_image();
    void send_boot_image();
    void send_instruments();
    bool instruments_fit() const;
    kitty::Placement image_place() const;
    void hide_image();
    void wait_until(double deadline_ms);

    LinkClient& link_;
    ftxui::App app_;
    ImageSender images_;
    InstrumentPainter instruments_;
    BootPainter boot_painter_;
    QuitConfirmation quit_;
    PadInput pad_;
    std::optional<bool> told_a_use_;  ///< 通信係に最後に伝えた、A を画面で使うか
    double told_a_use_ms_ = 0;
    ScreenState state_;
    ftxui::Box image_box_;
    TerminalSize terminal_;
    bool image_shown_ = false;
    bool boot_image_shown_ = false;  ///< 出ている絵が、起動画面のものか
};
