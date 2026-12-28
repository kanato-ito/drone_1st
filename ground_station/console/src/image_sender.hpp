#pragma once

#include <cstdint>
#include <ftxui/component/event.hpp>
#include <functional>
#include <optional>
#include <span>
#include <string>

#include "kitty.hpp"

/// 絵を送った結果の数。細かい数字の欄に出す。
struct ImageCounts {
    std::uint64_t shown = 0;    ///< 送った絵の数
    std::uint64_t skipped = 0;  ///< 前の絵の返事がまだで、休んだ数
    std::uint64_t errors = 0;
    std::string last_error;

    void add_error(const std::string& reason) {
        ++errors;
        last_error = reason;
    }
};

/// 絵をターミナルへ送り、返事を待つ。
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

    /// 絵を描く関数。渡された置き場所（RGBA、1画素4バイト）に描く。
    using Paint = std::function<void(std::span<std::uint8_t>)>;

    /// 絵を1枚、paint に描かせて送る。前の絵の返事がまだなら、描かずに休む。
    void send(int width_px, int height_px, const kitty::Placement& place, const Paint& paint);

    /// イベントが画像の返事の一部なら true。
    bool on_event(const ftxui::Event& event);

    const ImageCounts& counts() const { return counts_; }

    /// 出ている絵を消す。
    void clear();
    /// 絵を消し、残った共有メモリも片づける。
    void stop();

private:
    struct Waiting {
        std::uint32_t id;
        double since_ms;
    };

    bool ready();
    static std::string shared_memory_name(std::uint32_t id);
    static void remove_shared_memory();

    kitty::ReplyReader replies_;
    std::uint32_t next_id_ = 1;
    std::optional<Waiting> waiting_;
    bool supported_ = false;
    double asked_ms_ = 0;
    ImageCounts counts_;
};
