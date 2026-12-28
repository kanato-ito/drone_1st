#include "boot_painter.hpp"

#include <algorithm>
#include <cmath>

#include "drawing.hpp"

namespace {

using drawing::Color;

constexpr Color rgb(double r, double g, double b) { return {r / 255, g / 255, b / 255}; }
constexpr Color kLogoBlue = rgb(60, 132, 219);
constexpr Color kLogoReady = rgb(230, 230, 239);  ///< 点検が全部終わったあと
constexpr Color kLine{1, 1, 1};
constexpr double kOverlap = 0.4 / 24;  ///< ドットの間にすき間が見えないように、右と下へ重ねる割合

/// ロゴを斜めに走る光。3秒で1周し、色は下の表の間を直線で補う。
Color glint_color(int column, int row, double seconds) {
    struct Stop {
        double at;
        Color color;
    };
    static constexpr std::array<Stop, 6> kStops = {{{0, kLogoBlue},
                                                    {0.040, rgb(143, 191, 247)},
                                                    {0.067, rgb(242, 247, 253)},
                                                    {0.120, rgb(163, 203, 250)},
                                                    {0.213, kLogoBlue},
                                                    {1, kLogoBlue}}};
    constexpr double kPeriodSeconds = 3;
    constexpr double kDelay = 0.533;  ///< 左上から右下までの遅れ（1周に対する割合）
    double p = seconds / kPeriodSeconds - kDelay * (column + row) / (kLogoColumns + kLogoRows - 2);
    p -= std::floor(p);
    std::size_t i = 0;
    while (i + 2 < kStops.size() && p > kStops[i + 1].at) ++i;
    const Stop &a = kStops[i], &b = kStops[i + 1];
    const double t = (p - a.at) / (b.at - a.at);
    return {std::lerp(a.color.r, b.color.r, t), std::lerp(a.color.g, b.color.g, t), std::lerp(a.color.b, b.color.b, t)};
}

/// 線の太さ [画素]。姿勢計の水平線と同じ
double line_width(const PixelRect& instruments) {
    return InstrumentPainter::kHorizonWidth * instruments.height / InstrumentPainter::kHeight;
}

void draw_logo(CGContextRef c, const BootPicture& picture, const BootFrame& frame, bool glint, double seconds) {
    const PixelRect& logo = picture.logo;
    const double rest_y = logo.y + logo.height / 2;
    const double center_y = std::lerp(rest_y, picture.instruments ? picture.horizon_y() : rest_y, frame.logo_move);
    const double width = logo.width / kLogoColumns;
    const double height = logo.height / kLogoRows * frame.logo_height;
    const SavedState saved(c);
    CGContextSetShouldAntialias(c, false);  // ふちをぼかすと、ドットの間に細い線が見えてしまう
    for (int row = 0; row < kLogoRows; ++row) {
        for (int column = 0; column < kLogoColumns; ++column) {
            if (kLogo[static_cast<std::size_t>(row)][column] != '#') continue;
            drawing::set_color(c, glint ? glint_color(column, row, seconds) : kLogoReady);
            const double y = center_y + (row - kLogoRows / 2.0) * height;
            CGContextFillRect(c, CGRectMake(logo.x + column * width, y, width * (1 + kOverlap), height * (1 + kOverlap)));
        }
    }
}

/// ロゴがつぶれた線。左端は動かさず、右端だけを姿勢計の幅まで縮める。
void draw_line(CGContextRef c, const BootPicture& picture, const BootFrame& frame) {
    const PixelRect& to = *picture.instruments;
    const double thickness = line_width(to);
    drawing::set_color(c, kLine);
    CGContextFillRect(c, CGRectMake(to.x, picture.horizon_y() - thickness / 2,
                                    std::lerp(picture.logo.width, to.width, frame.line_shrink), thickness));
}

/// 姿勢計とヨーの帯。目盛りが出る間に、水平から本当の姿勢へなめらかに移す。
void draw_instruments(CGContextRef c, const PixelRect& rect, const BootFrame& frame, const InstrumentPainter& painter,
                      std::optional<Telemetry> telemetry, const Limits& limits) {
    const double follow = ease_in_out(frame.reveal.marks);
    if (telemetry) {
        for (double* angle : {&telemetry->attitude.roll, &telemetry->attitude.pitch, &telemetry->target.roll,
                              &telemetry->target.pitch}) {
            *angle *= follow;
        }
    }
    const SavedState saved(c);
    CGContextTranslateCTM(c, rect.x, rect.y);
    CGContextScaleCTM(c, rect.width / InstrumentPainter::kWidth, rect.height / InstrumentPainter::kHeight);
    painter.draw(c, telemetry, limits, {.open = frame.open, .marks = frame.reveal.marks, .yaw = frame.reveal.first});
}

}  // namespace

double BootPicture::horizon_y() const {
    return instruments->y + instruments->height * (InstrumentPainter::kSide / 2) / InstrumentPainter::kHeight;
}

BootPicture boot_picture(const TerminalSize& terminal, const BootLayout& layout,
                         const std::optional<kitty::Placement>& instruments) {
    // 窓の大きさを割った値には、文字に使われない余りが入る。切り捨てると、本当の1文字の画素数になる
    const double cell_width = std::max(std::floor(terminal.cell_width), 1.0);
    const double cell_height = std::max(std::floor(terminal.cell_height), 1.0);
    BootPicture picture;
    picture.place = {.left = kLeftMargin, .top = 0, .columns = static_cast<int>(std::ceil(layout.logo_columns)),
                     .rows = layout.state_row};
    picture.logo = {.x = 0,
                    .y = layout.logo_top * cell_height,
                    .width = layout.logo_columns * cell_width,
                    .height = layout.logo_rows * cell_height};
    if (instruments) {
        const kitty::Placement& to = *instruments;
        picture.instruments = PixelRect{(to.left - kLeftMargin) * cell_width, to.top * cell_height,
                                        to.columns * cell_width, to.rows * cell_height};
        picture.place.columns = std::max(picture.place.columns, to.left - kLeftMargin + to.columns);
        picture.place.rows = std::max(picture.place.rows, to.top + to.rows);
    }
    picture.width_px = static_cast<int>(picture.place.columns * cell_width);
    picture.height_px = static_cast<int>(picture.place.rows * cell_height);
    return picture;
}

void BootPainter::paint(const BootPicture& picture, const BootFrame& frame, bool glint, double seconds,
                        const std::optional<Telemetry>& telemetry, const Limits& limits,
                        std::span<std::uint8_t> rgba) const {
    const Context context = drawing::make_context(picture.width_px, picture.height_px, rgba);
    CGContextRef c = context.get();
    if (frame.logo_shown && picture.logo.height > 0) draw_logo(c, picture, frame, glint, seconds);
    if (!picture.instruments) return;
    if (frame.line_shown) draw_line(c, picture, frame);
    if (frame.open > 0) draw_instruments(c, *picture.instruments, frame, instruments_, telemetry, limits);
}
