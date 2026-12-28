#pragma once

#include <ftxui/component/event.hpp>
#include <ftxui/dom/elements.hpp>
#include <ftxui/screen/box.hpp>

#include "boot.hpp"
#include "flight_view.hpp"
#include "image_sender.hpp"
#include "layout.hpp"
#include "files.hpp"
#include "link_client.hpp"
#include "pad_input.hpp"
#include "param_page.hpp"
#include "settings_page.hpp"

/// 数字キーで切り替える画面
enum class Page { flight = 1, params = 2, settings = 3 };

/// 画面を組み立てるのに要るもの。
struct ScreenState {
    Page page = Page::flight;
    Boot boot;                 ///< 起動画面。何もしなければ、終わった状態
    BootLayout boot_layout;
    bool details = false;      ///< 細かい数字を出す
    bool asking_quit = false;  ///< 「もう一度 Ctrl+C で終わります」と出す
    bool too_small = false;    ///< 窓が小さくて、絵の場所が足りない
    Layout layout;
    FlightView view;
    ParamPage params{param_sets_path()};
    SettingsPage settings;
    std::string drone_host;  ///< 覚えている機体の IP（空なら送らない）

    /// 今の画面が、すべてのキーを受けるか（文字の入力中など）
    bool page_takes_all_keys() const {
        return (page == Page::params && params.takes_all_keys()) ||
               (page == Page::settings && settings.takes_all_keys());
    }

    /// A を「決定」に使う画面か。使う間は、通信係が A をアームに使わない。
    bool uses_a_button() const { return page == Page::params; }

    /// 起動画面でのキー。Enter と 1 で Flight、2 で Params、3 で Settings へ飛ぶ。
    /// 起動画面の間は、ほかのキーも受けて捨てるので true を返す。
    bool on_boot_key(const ftxui::Event& event);

    /// コントローラーの操作。起動画面では RB で Flight へ飛ぶだけ。そのあとは、画面の切り替えはどの画面でも、ほかは Params だけで効く。機体へ送るものがあれば返す。
    std::vector<LinkRequest> on_pad(PadAction action, const LinkState& link, double now_ms);

    bool shows_instruments() const { return page == Page::flight && layout.instruments; }
};

/// 文字の画面を組み立てる。絵の場所は空けておき、実際に置かれた位置を image_box に入れる。
ftxui::Element build_screen(const ScreenState& state, const LinkState& link, const ImageCounts& images,
                            ftxui::Box& image_box);
