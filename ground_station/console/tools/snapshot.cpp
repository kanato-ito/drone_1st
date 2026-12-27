// 計器の絵を1枚 PNG に書き出す。見た目を確かめるための道具。
//   snapshot 状態.json 幅[画素] ファイル.png
#include <ImageIO/ImageIO.h>

#include <iostream>
#include <string>
#include <vector>

#include "instruments.hpp"
#include "sample_state.hpp"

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

}  // namespace

int main(int argc, char** argv) {
    if (argc != 4) {
        std::cerr << "Usage: snapshot STATUS.json WIDTH FILE.png\n";
        return 2;
    }
    const int width = std::stoi(argv[2]);
    const int height = InstrumentPainter::height_for(width);
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4);
    const FlightView view = make_flight_view(read_sample_state(argv[1]));
    InstrumentPainter().paint(view.telemetry, view.limits, width, rgba);
    if (!write_png(rgba, width, height, argv[3])) {
        std::cerr << "PNG を書けない\n";
        return 1;
    }
    return 0;
}
