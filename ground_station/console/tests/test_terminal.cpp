// 端末に絵を出す部分：画像の返事、絵の描き方、共有メモリ
#include <system_error>
#include <vector>

#include "check.hpp"
#include "instruments.hpp"
#include "kitty.hpp"
#include "shared_memory.hpp"

namespace {

/// FTXUI が画像の返事を届けるのと同じ形で、1文字ずつ渡す。全部が返事として扱われたら true。
bool feed_text(kitty::ReplyReader& reader, const std::string& body) {
    bool consumed = true;
    for (const char ch : body) consumed = reader.feed(ftxui::Event::Character(ch)) && consumed;
    return consumed;
}

void test_reply_is_not_a_key() {
    kitty::ReplyReader reader;
    check(reader.feed(ftxui::Event::Special("\x1b_")), "返事の始まりを取り除く");
    check(!reader.feed(ftxui::Event::Custom), "途中の描き直しの合図は通す");
    check(feed_text(reader, "Gi=2;OK"), "返事の中の文字（= など）を取り除く");
    check(!reader.take(), "終わりまで届かないうちは返事を出さない");
    check(reader.feed(ftxui::Event::Special("\x1b\\")), "返事の終わりを取り除く");
    const auto reply = reader.take();
    check(reply && reply->id == 2 && reply->message == "OK", "返事の番号と中身を読む");
    check(!reader.take(), "返事は1回だけ取り出せる");
    check(!reader.feed(ftxui::Event::Character('q')), "返事のあとの q はキーのまま");
}

void test_broken_reply() {
    kitty::ReplyReader reader;
    reader.feed(ftxui::Event::Special("\x1b_"));
    check(!reader.feed(ftxui::Event::Character('q')), "Alt+_ のあとの q はキーのまま");
    reader.feed(ftxui::Event::Special("\x1b_"));
    feed_text(reader, "Gi=x;OK");
    reader.feed(ftxui::Event::Special("\x1b\\"));
    check(!reader.take(), "番号が読めない返事は捨てる");
}

void test_base64() {
    check(kitty::base64("") == "", "base64 空");
    check(kitty::base64("M") == "TQ==", "base64 1バイト");
    check(kitty::base64("Ma") == "TWE=", "base64 2バイト");
    check(kitty::base64("Man/") == "TWFuLw==", "base64 4バイト");
}

void test_painter() {
    const int width = 290, height = InstrumentPainter::height_for(width);
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(width * height * 4));
    const InstrumentPainter painter;
    painter.paint(Telemetry{}, Limits{}, width, rgba);
    const auto pixel = [&](int x, int y) { return &rgba[static_cast<std::size_t>((y * width + x) * 4)]; };
    check(pixel(30, 60)[2] > pixel(30, 60)[0], "水平なら上は空（青が強い）");
    check(pixel(30, 230)[0] > pixel(30, 230)[2], "水平なら下は地面（赤が強い）");
    check(pixel(145, 295)[3] == 0, "2つの計器の間は透明");
    const int blue = pixel(30, 60)[2];
    painter.paint(std::nullopt, Limits{}, width, rgba);
    check(pixel(30, 60)[2] < blue * 0.6 && pixel(30, 60)[3] == 255, "ログが無ければ暗くする");
    bool thrown = false;
    try {
        painter.paint(Telemetry{}, Limits{}, width + 1, rgba);
    } catch (const std::invalid_argument&) {
        thrown = true;
    }
    check(thrown, "置き場所が小さければ描かない");
}

void test_shared_memory() {
    const std::string name = "/dronecon-test";
    SharedMemory::remove(name);
    {
        SharedMemory memory(name, 100);
        memory.bytes()[99] = 7;
    }
    bool thrown = false;
    try {
        SharedMemory again(name, 100);
    } catch (const std::system_error&) {
        thrown = true;
    }
    check(thrown, "同じ名前が残っていれば作れない");
    SharedMemory::remove(name);
    const SharedMemory again(name, 100);
    check(true, "消せばまた作れる");
    SharedMemory::remove(name);
}

}  // namespace

void test_terminal() {
    test_reply_is_not_a_key();
    test_broken_reply();
    test_base64();
    test_painter();
    test_shared_memory();
}
