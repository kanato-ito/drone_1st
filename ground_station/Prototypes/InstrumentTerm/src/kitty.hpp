#pragma once

#include <cstdint>
#include <ftxui/component/event.hpp>
#include <optional>
#include <string>
#include <string_view>

/// kitty の画像表示の方式。命令は ESC _ G … ESC \ の形で、ターミナルへ文字として書く。
/// https://sw.kovidgoyal.net/kitty/graphics-protocol/
namespace kitty {

/// 画像を出す場所と大きさ。left・top は文字の位置で、左上が 0。
struct Placement {
    int left = 0;
    int top = 0;
    int columns = 0;
    int rows = 0;
};

/// 共有メモリに置いた RGBA の画像を出す命令。処理が済むと返事が来る。
std::string show_shared_memory(std::uint32_t id, const std::string& name, int width, int height,
                               const Placement& place);

/// 画像を1枚消す命令（返事なし）。
std::string remove_image(std::uint32_t id);

/// 画像を全部消す命令（返事なし）。
std::string remove_all_images();

/// 画像に対応しているかを聞く命令。対応していれば、この id で OK の返事が来る。
std::string query_support(std::uint32_t id);

std::string base64(std::string_view bytes);

/// 命令への返事。message は "OK" か、誤りの文。
struct Reply {
    std::uint32_t id = 0;
    std::string message;
};

/// FTXUI のイベントの中から、画像の返事を拾い出す。
///
/// FTXUI は画像の返事を知らないので、次のようにばらばらのイベントで届ける。
///   特別なキー "ESC _"、文字 "G"、文字 "i"、文字 "="、…、特別なキー "ESC \"
/// そのままだと中の文字がキー入力に化けるので、始まりから終わりまでを集めて取り除く。
class ReplyReader {
public:
    /// イベントが返事の一部なら true（キーとして扱ってはいけない）。
    bool feed(const ftxui::Event& event);

    /// 最後まで届いた返事を1つ取り出す。無ければ空。
    std::optional<Reply> take();

private:
    bool reading_ = false;
    std::string body_;
    std::optional<Reply> reply_;
};

}  // namespace kitty
