// 端末が無くても確かめられる部分の試験。assert ではなく自前の確かめ方にして、Release でも動くようにする。
#include <cmath>
#include <iostream>

#include "instruments.hpp"
#include "kitty.hpp"
#include "options.hpp"
#include "screen.hpp"
#include "shared_memory.hpp"

namespace {

int failures = 0;

void check(bool ok, const std::string& what) {
    if (!ok) ++failures;
    std::cout << (ok ? "ok    " : "FAIL  ") << what << "\n";
}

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

void test_options() {
    const auto options = parse_options({"--fps", "60", "--seconds", "1.5", "--report", "a.txt"});
    check(options && options->fps == 60 && options->seconds == 1.5 && options->report == "a.txt", "引数を読む");
    check(!parse_options({"--fps", "x"}), "数でない引数は誤り");
    check(!parse_options({"--fps"}), "値の無い引数は誤り");
    check(!parse_options({"--other", "1"}), "知らない引数は誤り");
}

void test_image_size() {
    const ImageSize wide = choose_image_size({90, 48, 16, 34.4});
    check(wide.columns == 44 && wide.rows == 24 && wide.width_px == 704, "ふつうの窓では 44 文字の幅");
    const ImageSize low = choose_image_size({90, 30, 16, 34.4});
    check(low.rows == 15 && low.columns < 44, "低い窓では縦に合わせて小さくする");
}

void test_painter() {
    const int width = 290, height = InstrumentPainter::height_for(width);
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(width * height * 4));
    const InstrumentPainter painter;
    painter.paint(Attitude{}, width, rgba);
    const auto pixel = [&](int x, int y) { return &rgba[static_cast<std::size_t>((y * width + x) * 4)]; };
    check(pixel(30, 60)[2] > pixel(30, 60)[0], "水平なら上は空（青が強い）");
    check(pixel(30, 230)[0] > pixel(30, 230)[2], "水平なら下は地面（赤が強い）");
    check(pixel(145, 295)[3] == 0, "2つの計器の間は透明");
    bool thrown = false;
    try {
        painter.paint(Attitude{}, width + 1, rgba);
    } catch (const std::invalid_argument&) {
        thrown = true;
    }
    check(thrown, "置き場所が小さければ描かない");
}

void test_shared_memory() {
    const std::string name = "/instterm-test";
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

int main() {
    test_reply_is_not_a_key();
    test_broken_reply();
    test_base64();
    test_options();
    test_image_size();
    test_painter();
    test_shared_memory();
    std::cout << (failures == 0 ? "ALL PASS\n" : "FAIL\n");
    return failures == 0 ? 0 : 1;
}
