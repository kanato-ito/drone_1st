#include "instruments.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>
#include <stdexcept>

namespace {

constexpr double kDegrees = 180 / std::numbers::pi;
constexpr double kSide = InstrumentPainter::kSide;
constexpr double kCenter = kSide / 2;
constexpr double kScaleRadius = kCenter - 14;    ///< 上の弧の目盛りの半径
constexpr double kPitchScale = kCenter / 45;     ///< ピッチ 1° の長さ（上下 ±45° が見える）
constexpr double kYawSpan = 90;                  ///< ヨーの帯に見える範囲（左右それぞれ）[°]
constexpr double kYawScale = kCenter / kYawSpan; ///< ヨー 1° の長さ

// ---- 色 ----

struct Color {
    double r, g, b, a = 1;
};
constexpr Color kSky{0.20, 0.45, 0.78};
constexpr Color kGround{0.52, 0.34, 0.17};
constexpr Color kSymbol{1.0, 0.82, 0.10};
constexpr Color kTarget{1.0, 0.35, 0.85};
constexpr Color kPanel{0.12, 0.12, 0.12};
constexpr Color kFrame{1, 1, 1, 0.15};
constexpr Color kWhite{1, 1, 1};
constexpr Color kDimWhite{1, 1, 1, 0.8};
constexpr Color kGray{0.6, 0.6, 0.6};
constexpr Color kShade{0, 0, 0, 0.55};  ///< ログが無いときにかぶせる
constexpr Color kOrange{1.0, 0.573, 0.188};
constexpr Color kRed{1.0, 0.259, 0.271};

/// 塗る色と線の色を、両方いっぺんに決める。
void set_color(CGContextRef c, const Color& color) {
    CGContextSetRGBFillColor(c, color.r, color.g, color.b, color.a);
    CGContextSetRGBStrokeColor(c, color.r, color.g, color.b, color.a);
}

// ---- 線と形 ----

struct Dash {
    double on = 0;  ///< 0 なら実線
    double off = 0;
};

void set_line(CGContextRef c, double width, Dash dash = {}) {
    const CGFloat lengths[] = {dash.on, dash.off};
    CGContextSetLineWidth(c, width);
    CGContextSetLineDash(c, 0, lengths, dash.on > 0 ? 2 : 0);
}

void line(CGContextRef c, double x1, double y1, double x2, double y2) {
    CGContextMoveToPoint(c, x1, y1);
    CGContextAddLineToPoint(c, x2, y2);
    CGContextStrokePath(c);
}

/// 頂点が (x, top) で、下へ広がる三角形の道筋を作る。
void add_triangle(CGContextRef c, double x, double top, double half_width, double height) {
    CGContextMoveToPoint(c, x, top);
    CGContextAddLineToPoint(c, x - half_width, top + height);
    CGContextAddLineToPoint(c, x + half_width, top + height);
    CGContextClosePath(c);
}

void add_rounded_rect(CGContextRef c, CGRect rect, double radius) {
    const CGFloat left = CGRectGetMinX(rect), right = CGRectGetMaxX(rect);
    const CGFloat top = CGRectGetMinY(rect), bottom = CGRectGetMaxY(rect);
    CGContextMoveToPoint(c, left + radius, top);
    CGContextAddArcToPoint(c, right, top, right, bottom, radius);
    CGContextAddArcToPoint(c, right, bottom, left, bottom, radius);
    CGContextAddArcToPoint(c, left, bottom, left, top, radius);
    CGContextAddArcToPoint(c, left, top, right, top, radius);
    CGContextClosePath(c);
}

void fill_circle(CGContextRef c, double x, double y, double radius) {
    CGContextFillEllipseInRect(c, CGRectMake(x - radius, y - radius, radius * 2, radius * 2));
}

/// 姿勢計の中心のまわりに回す。y が下向きなので、+ が時計回り。
void rotate_about_center(CGContextRef c, double degrees) {
    CGContextTranslateCTM(c, kCenter, kCenter);
    CGContextRotateCTM(c, degrees / kDegrees);
    CGContextTranslateCTM(c, -kCenter, -kCenter);
}

// ---- 文字 ----

// 文字の太さ（Core Text の決まりで -1〜1）
constexpr double kRegular = 0;
constexpr double kMedium = 0.23;
constexpr double kBold = 0.4;

/// Mac の標準の書体。数字の幅はそろえる（値が変わっても揺れない）。
Font system_font(double size, double weight) {
    const int spacing_type = kNumberSpacingType;
    const int monospaced = kMonospacedNumbersSelector;
    const CFNumber type(CFNumberCreate(nullptr, kCFNumberIntType, &spacing_type));
    const CFNumber selector(CFNumberCreate(nullptr, kCFNumberIntType, &monospaced));
    const void* feature_keys[] = {kCTFontFeatureTypeIdentifierKey, kCTFontFeatureSelectorIdentifierKey};
    const void* feature_values[] = {type.get(), selector.get()};
    const CFDictionary feature(CFDictionaryCreate(nullptr, feature_keys, feature_values, 2,
                                                  &kCFTypeDictionaryKeyCallBacks,
                                                  &kCFTypeDictionaryValueCallBacks));
    const void* features[] = {feature.get()};
    const CFArray feature_list(CFArrayCreate(nullptr, features, 1, &kCFTypeArrayCallBacks));

    const CFNumber weight_number(CFNumberCreate(nullptr, kCFNumberDoubleType, &weight));
    const void* trait_keys[] = {kCTFontWeightTrait};
    const void* trait_values[] = {weight_number.get()};
    const CFDictionary traits(CFDictionaryCreate(nullptr, trait_keys, trait_values, 1,
                                                 &kCFTypeDictionaryKeyCallBacks,
                                                 &kCFTypeDictionaryValueCallBacks));

    const void* keys[] = {kCTFontFamilyNameAttribute, kCTFontTraitsAttribute, kCTFontFeatureSettingsAttribute};
    const void* values[] = {CFSTR(".AppleSystemUIFont"), traits.get(), feature_list.get()};
    const CFDictionary attributes(CFDictionaryCreate(nullptr, keys, values, 3, &kCFTypeDictionaryKeyCallBacks,
                                                     &kCFTypeDictionaryValueCallBacks));
    const FontDescriptor descriptor(CTFontDescriptorCreateWithAttributes(attributes.get()));
    return Font(CTFontCreateWithFontDescriptor(descriptor.get(), size, nullptr));
}

enum class Align { left, center, right };

/// 文字を1行書く。x はそろえる位置、y は文字の高さの真ん中。色は set_color で決めておく。
void text(CGContextRef c, const Font& font, const std::string& string, double x, double y, Align align) {
    const CFString cf_string(CFStringCreateWithCString(nullptr, string.c_str(), kCFStringEncodingUTF8));
    const void* keys[] = {kCTFontAttributeName, kCTForegroundColorFromContextAttributeName};
    const void* values[] = {font.get(), kCFBooleanTrue};
    const CFDictionary attributes(CFDictionaryCreate(nullptr, keys, values, 2, &kCFTypeDictionaryKeyCallBacks,
                                                     &kCFTypeDictionaryValueCallBacks));
    const CFAttributedText attributed(CFAttributedStringCreate(nullptr, cf_string.get(), attributes.get()));
    const TextLine line(CTLineCreateWithAttributedString(attributed.get()));

    CGFloat ascent = 0, descent = 0;
    const double width = CTLineGetTypographicBounds(line.get(), &ascent, &descent, nullptr);
    if (align == Align::center) x -= width / 2;
    if (align == Align::right) x -= width;
    // 絵全体は y を下向きにしてあるので、文字だけ上下を戻す
    CGContextSetTextMatrix(c, CGAffineTransformMakeScale(1, -1));
    CGContextSetTextPosition(c, x, y + (ascent - descent) / 2);
    CTLineDraw(line.get(), c);
}

// ---- 機体の印 ----

/// 機体の印（後ろから見た形）。上に三角があり、弧の目盛りを指す。
void aircraft(CGContextRef c, double roll_deg, bool is_target) {
    const SavedState saved(c);
    rotate_about_center(c, roll_deg);
    set_color(c, is_target ? kTarget : kSymbol);
    CGContextSetLineCap(c, kCGLineCapRound);
    CGContextSetLineJoin(c, kCGLineJoinRound);

    // 左右の翼（side = -1 が左、+1 が右）
    set_line(c, is_target ? 2.5 : 6, is_target ? Dash{7, 5} : Dash{});
    const double wing = kSide * 0.36;
    for (const double side : {-1.0, 1.0}) {
        CGContextMoveToPoint(c, kCenter + side * wing, kCenter);
        CGContextAddLineToPoint(c, kCenter + side * kSide * 0.11, kCenter);
        CGContextAddLineToPoint(c, kCenter + side * kSide * 0.06, kCenter + kSide * 0.045);
    }
    CGContextStrokePath(c);
    if (!is_target) {
        fill_circle(c, kCenter, kCenter, 5);
        fill_circle(c, kCenter + wing, kCenter, 7);  // 右の翼の端の印（どちらが右か分かるように）
    }

    // 弧を指す三角
    CGContextSetLineCap(c, kCGLineCapButt);
    CGContextSetLineJoin(c, kCGLineJoinMiter);
    set_line(c, is_target ? 2 : 3, is_target ? Dash{4, 3} : Dash{});
    add_triangle(c, kCenter, kCenter - kScaleRadius + 20, 9, 16);
    CGContextStrokePath(c);
}

/// 角度を -180°（含まない）から 180° に直す。
int wrap_degrees(int degrees) {
    int d = degrees % 360;
    if (d > 180) d -= 360;
    if (d <= -180) d += 360;
    return d;
}

}  // namespace

int InstrumentPainter::height_for(int width) { return static_cast<int>(std::lround(width * kHeight / kWidth)); }

InstrumentPainter::InstrumentPainter()
    : color_space_(CGColorSpaceCreateWithName(kCGColorSpaceSRGB)),
      small_font_(system_font(10, kRegular)),
      small_medium_font_(system_font(10, kMedium)),
      small_bold_font_(system_font(10, kBold)),
      large_bold_font_(system_font(17, kBold)) {}

void InstrumentPainter::paint(const std::optional<Telemetry>& telemetry, const Limits& limits, int width,
                              std::span<std::uint8_t> rgba) const {
    const int height = height_for(width);
    const std::size_t bytes_per_row = static_cast<std::size_t>(width) * 4;
    if (rgba.size() < bytes_per_row * static_cast<std::size_t>(height)) {
        throw std::invalid_argument("絵の置き場所が小さい");
    }
    const Context context(CGBitmapContextCreate(rgba.data(), width, height, 8, bytes_per_row, color_space_.get(),
                                                static_cast<CGBitmapInfo>(kCGImageAlphaPremultipliedLast)));
    if (!context) throw std::runtime_error("絵を描く準備ができない");
    CGContextRef c = context.get();

    // 左上を (0, 0)、y を下向きにして、幅を kWidth とみなす
    CGContextClearRect(c, CGRectMake(0, 0, width, height));
    CGContextTranslateCTM(c, 0, height);
    CGContextScaleCTM(c, width / kWidth, -height / kHeight);

    const Telemetry shown = telemetry.value_or(Telemetry{});
    attitude_indicator(c, shown, limits);
    {
        const SavedState saved(c);
        CGContextTranslateCTM(c, 0, kSide + kGap);
        yaw_tape(c, shown);
    }
    if (!telemetry) no_log(c);
}

/// 2つの計器を暗くして、「ログなし」と書く。
void InstrumentPainter::no_log(CGContextRef c) const {
    set_color(c, kShade);
    add_rounded_rect(c, CGRectMake(0, 0, kSide, kSide), 14);
    add_rounded_rect(c, CGRectMake(0, kSide + kGap, kSide, kTapeHeight), 6);
    CGContextFillPath(c);
    set_color(c, kGray);
    text(c, large_bold_font_, "ログなし", kCenter, kCenter + 40, Align::center);
}

// ---- 姿勢計 ----

void InstrumentPainter::attitude_indicator(CGContextRef c, const Telemetry& t, const Limits& limits) const {
    const CGRect frame = CGRectMake(0, 0, kSide, kSide);
    {
        const SavedState saved(c);
        add_rounded_rect(c, frame, 14);
        CGContextClip(c);
        horizon(c, t);
        roll_scale(c, limits);
        aircraft(c, t.target.roll * kDegrees, true);
        aircraft(c, t.attitude.roll * kDegrees, false);
        set_color(c, kDimWhite);
        text(c, small_bold_font_, "L", 10, kCenter - 30, Align::left);
        text(c, small_bold_font_, "R", kSide - 10, kCenter - 30, Align::right);
    }
    set_color(c, kFrame);
    set_line(c, 2);
    add_rounded_rect(c, frame, 14);
    CGContextStrokePath(c);
}

void InstrumentPainter::horizon(CGContextRef c, const Telemetry& t) const {
    // ピッチは + が機首下げ。機首が下がると、境目は上がる（y が小さくなる）
    const double horizon_y = kCenter - t.attitude.pitch * kDegrees * kPitchScale;
    const double target_y = kCenter - t.target.pitch * kDegrees * kPitchScale;

    set_color(c, kSky);
    CGContextFillRect(c, CGRectMake(0, 0, kSide, kSide));
    set_color(c, kGround);
    CGContextFillRect(c, CGRectMake(0, horizon_y, kSide, std::max(0.0, kSide - horizon_y)));
    ladder(c, horizon_y);

    // 目標の境目（点線）
    set_color(c, kTarget);
    set_line(c, 2, {8, 5});
    line(c, 0, target_y, kSide, target_y);
}

/// 境目の太線と、10° ごとの横線（境目より上は実線、下は点線）
void InstrumentPainter::ladder(CGContextRef c, double horizon_y) const {
    set_color(c, kWhite);
    set_line(c, 2);
    line(c, 0, horizon_y, kSide, horizon_y);
    for (int degrees = -40; degrees <= 40; degrees += 10) {
        if (degrees == 0) continue;
        const double y = horizon_y - degrees * kPitchScale;
        const double half = kSide * (degrees % 20 == 0 ? 0.33 : 0.2) / 2;
        set_line(c, 1.5, degrees < 0 ? Dash{6, 4} : Dash{});
        line(c, kCenter - half, y, kCenter + half, y);
        const std::string label = std::to_string(std::abs(degrees));
        text(c, small_medium_font_, label, kCenter - half - 6, y, Align::right);
        text(c, small_medium_font_, label, kCenter + half + 6, y, Align::left);
    }
}

/// 上の弧の目盛り（固定）。0・±10・±20 は白、取り上げは橙、非常停止は赤
void InstrumentPainter::roll_scale(CGContextRef c, const Limits& limits) const {
    const auto mark = [c](double degrees, double length, const Color& color) {
        const SavedState saved(c);
        rotate_about_center(c, degrees);
        set_color(c, color);
        CGContextFillRect(c, CGRectMake(kCenter - 1.5, kCenter - kScaleRadius, 3, length));
    };
    mark(0, 16, kWhite);
    for (const double side : {-1.0, 1.0}) {
        mark(side * 10, 9, kWhite);
        mark(side * 20, 9, kWhite);
        mark(side * limits.takeover_tilt * kDegrees, 16, kOrange);
        mark(side * limits.estop_tilt * kDegrees, 18, kRed);
    }
}

// ---- ヨーの帯 ----

void InstrumentPainter::yaw_tape(CGContextRef c, const Telemetry& t) const {
    const SavedState saved(c);
    const double yaw = t.attitude.yaw * kDegrees;
    add_rounded_rect(c, CGRectMake(0, 0, kSide, kTapeHeight), 6);
    CGContextClip(c);
    set_color(c, kPanel);
    CGContextFillRect(c, CGRectMake(0, 0, kSide, kTapeHeight));
    yaw_ticks(c, yaw);

    // 目標の印。左にあれば、左へ回せばよい。帯の外なら出さない
    const double difference = std::remainder(t.target.yaw * kDegrees - yaw, 360.0);
    if (std::abs(difference) <= kYawSpan) {
        set_color(c, kTarget);
        CGContextFillRect(c, CGRectMake(kCenter - difference * kYawScale - 2, 13, 4, 18));
    }

    // 今の向きの三角と数字
    set_color(c, kSymbol);
    add_triangle(c, kCenter, 30, 7, 12);
    CGContextFillPath(c);
    text(c, small_font_, std::format("Yaw {:+.0f}°", yaw), kSide - 6, 34, Align::right);
}

/// 10° ごとの目盛り。30° ごとに長くして、数を付ける
void InstrumentPainter::yaw_ticks(CGContextRef c, double yaw_deg) const {
    const int first = static_cast<int>(std::floor((yaw_deg - kYawSpan) / 10)) * 10;
    const int last = static_cast<int>(std::ceil((yaw_deg + kYawSpan) / 10)) * 10;
    set_color(c, kDimWhite);
    for (int degrees = first; degrees <= last; degrees += 10) {
        const double x = kCenter - (degrees - yaw_deg) * kYawScale;
        const bool major = degrees % 30 == 0;
        CGContextFillRect(c, CGRectMake(x - 0.75, major ? 1 : 0, 1.5, major ? 12 : 6));
        if (major) {
            text(c, small_medium_font_, std::to_string(wrap_degrees(degrees)), x, 20.5, Align::center);
        }
    }
}
