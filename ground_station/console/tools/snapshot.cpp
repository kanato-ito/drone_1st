// 計器の絵を1枚 PNG に書き出す。見た目を確かめるための道具。
//   snapshot 状態.json 幅[画素] ファイル.png
//   snapshot 状態.json 列x行 ファイル.png 秒     起動画面（点検が全部終わってからの時間。負なら起動中）
#include <ImageIO/ImageIO.h>

#include <iostream>
#include <string>
#include <vector>

#include "boot_painter.hpp"
#include "instruments.hpp"
#include "sample_boot.hpp"
#include "sample_state.hpp"
#include "screen_text.hpp"

using Url = std::unique_ptr<const __CFURL, CFReleaser>;
using Image = std::unique_ptr<CGImage, CFReleaser>;
using ImageDestination = std::unique_ptr<CGImageDestination, CFReleaser>;

namespace {

bool write_png(std::vector<std::uint8_t>& rgba, int width, int height, const std::string& path) {
    const ColorSpace space(CGColorSpaceCreateWithName(kCGColorSpaceSRGB));
    const Context context(CGBitmapContextCreate(rgba.data(), width, height, 8, static_cast<std::size_t>(width) * 4,
                                                space.get(),
                                                static_cast<CGBitmapInfo>(kCGImageAlphaPremultipliedLast)));
    const Image image(CGBitmapContextCreateImage(context.get()));
    const Url url(CFURLCreateFromFileSystemRepresentation(
        nullptr, reinterpret_cast<const UInt8*>(path.data()), static_cast<CFIndex>(path.size()), false));
    const ImageDestination destination(CGImageDestinationCreateWithURL(url.get(), CFSTR("public.png"), 1, nullptr));
    if (!destination) return false;
    CGImageDestinationAddImage(destination.get(), image.get(), nullptr);
    return CGImageDestinationFinalize(destination.get());
}

int report(bool written) {
    if (!written) std::cerr << "PNG を書けない\n";
    return written ? 0 : 1;
}

int write_boot(const LinkState& sample, const std::string& size, const std::string& path, double seconds) {
    const LinkState link = ready_link(sample);
    const int columns = std::stoi(size), rows = std::stoi(size.substr(size.find('x') + 1));
    ScreenState state = make_screen_state(columns, rows, link);
    ftxui::Box box;
    screen_text(columns, rows, state, link, &box);  // 計器の絵が置かれる場所を調べる
    const kitty::Placement place{box.x_min, box.y_min, box.x_max - box.x_min + 1, box.y_max - box.y_min + 1};
    const Boot boot = boot_at(link, seconds);
    const bool switching = seconds >= 0;
    const BootPicture picture = boot_picture({columns, rows, 16, 34.4}, state.boot_layout,
                                             switching ? std::optional(place) : std::nullopt);
    std::vector<std::uint8_t> rgba(picture.bytes());
    BootPainter().paint(picture, boot.frame(), !switching, boot.seconds(), state.view.telemetry, state.view.limits,
                        rgba);
    return report(write_png(rgba, picture.width_px, picture.height_px, path));
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 4 && argc != 5) {
        std::cerr << "Usage: snapshot STATUS.json WIDTH FILE.png\n"
                     "       snapshot STATUS.json COLUMNSxROWS FILE.png SECONDS\n";
        return 2;
    }
    const LinkState link = read_sample_state(argv[1]);
    if (argc == 5) return write_boot(link, argv[2], argv[3], std::stod(argv[4]));
    const int width = std::stoi(argv[2]);
    const int height = InstrumentPainter::height_for(width);
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4);
    const FlightView view = make_flight_view(link);
    InstrumentPainter().paint(view.telemetry, view.limits, width, rgba);
    return report(write_png(rgba, width, height, argv[3]));
}
