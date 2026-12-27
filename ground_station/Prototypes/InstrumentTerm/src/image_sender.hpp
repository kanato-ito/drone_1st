#pragma once

#include <cstdint>
#include <ftxui/component/event.hpp>
#include <optional>
#include <string>

#include "instruments.hpp"
#include "kitty.hpp"
#include "stats.hpp"

/// 計器の絵を描いてターミナルへ送り、返事を待つ。
///
/// 絵の番号は 1 と 2 を交互に使う。新しい絵を出してから古いほうを消すので、間が空かない。
class ImageSender {
public:
    enum class Support { unknown, yes, none };

    ImageSender() = default;
    ~ImageSender() { remove_shared_memory(); }
    ImageSender(const ImageSender&) = delete;
    ImageSender& operator=(const ImageSender&) = delete;

    /// 画像に対応しているかを問い合わせる。
    void start();
    /// 対応しているか。2秒たっても返事が無ければ none。
    Support check_support() const;

    /// 絵を1枚送る。前の絵の返事がまだなら、送らずに false を返す。
    bool send(const Attitude& attitude, int width_px, const kitty::Placement& place, Stats& stats);

    /// イベントが画像の返事の一部なら true。
    bool on_event(const ftxui::Event& event, Stats& stats);
    /// 端末から何か届いた時刻を覚える。
    void input_arrived(double time_ms);

    /// 出ている絵を消す。
    void clear();
    /// 絵を消し、残った共有メモリも片づける。
    void stop();

private:
    struct Waiting {
        std::uint32_t id;
        double since_ms;
        std::optional<double> arrived_ms;
    };

    bool ready(Stats& stats);
    static std::string shared_memory_name(std::uint32_t id);
    static void remove_shared_memory();

    InstrumentPainter painter_;
    kitty::ReplyReader replies_;
    std::uint32_t next_id_ = 1;
    std::optional<Waiting> waiting_;
    bool supported_ = false;
    double asked_ms_ = 0;
};
