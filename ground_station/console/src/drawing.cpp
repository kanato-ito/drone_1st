#include "drawing.hpp"

#include <algorithm>
#include <stdexcept>

namespace drawing {

void set_color(CGContextRef c, const Color& color) {
    CGContextSetRGBFillColor(c, color.r, color.g, color.b, color.a);
    CGContextSetRGBStrokeColor(c, color.r, color.g, color.b, color.a);
}

void set_line(CGContextRef c, double width, Dash dash) {
    const CGFloat lengths[] = {dash.on, dash.off};
    CGContextSetLineWidth(c, width);
    CGContextSetLineDash(c, 0, lengths, dash.on > 0 ? 2 : 0);
}

void line(CGContextRef c, double x1, double y1, double x2, double y2) {
    CGContextMoveToPoint(c, x1, y1);
    CGContextAddLineToPoint(c, x2, y2);
    CGContextStrokePath(c);
}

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

Context make_context(int width, int height, std::span<std::uint8_t> rgba) {
    const std::size_t bytes_per_row = static_cast<std::size_t>(width) * 4;
    if (rgba.size() < bytes_per_row * static_cast<std::size_t>(height)) {
        throw std::invalid_argument("絵の置き場所が小さい");
    }
    const ColorSpace color_space(CGColorSpaceCreateWithName(kCGColorSpaceSRGB));
    Context context(CGBitmapContextCreate(rgba.data(), width, height, 8, bytes_per_row, color_space.get(),
                                          static_cast<CGBitmapInfo>(kCGImageAlphaPremultipliedLast)));
    if (!context) throw std::runtime_error("絵を描く準備ができない");
    CGContextClearRect(context.get(), CGRectMake(0, 0, width, height));
    CGContextTranslateCTM(context.get(), 0, height);
    CGContextScaleCTM(context.get(), 1, -1);
    return context;
}

Layer::Layer(CGContextRef context, double opacity) : context_(context), active_(opacity < 1) {
    if (!active_) return;
    CGContextSaveGState(context_);
    CGContextSetAlpha(context_, std::max(opacity, 0.0));
    CGContextBeginTransparencyLayer(context_, nullptr);
}

Layer::~Layer() {
    if (!active_) return;
    CGContextEndTransparencyLayer(context_);
    CGContextRestoreGState(context_);
}

}  // namespace drawing
