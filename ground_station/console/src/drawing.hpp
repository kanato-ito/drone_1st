#pragma once

#include <cstdint>
#include <span>

#include "cg_types.hpp"

/// 計器と起動画面の絵で、共通に使う描き方。
namespace drawing {

struct Color {
    double r, g, b, a = 1;
};

/// 塗る色と線の色を、両方いっぺんに決める。
void set_color(CGContextRef c, const Color& color);

struct Dash {
    double on = 0;  ///< 0 なら実線
    double off = 0;
};
void set_line(CGContextRef c, double width, Dash dash = {});
void line(CGContextRef c, double x1, double y1, double x2, double y2);

/// 頂点が (x, top) で、下へ広がる三角形の道筋を作る。
void add_triangle(CGContextRef c, double x, double top, double half_width, double height);
void add_rounded_rect(CGContextRef c, CGRect rect, double radius);
void fill_circle(CGContextRef c, double x, double y, double radius);

/// RGBA（1画素4バイト）の置き場所に描く準備をする。始めは全部透明で、左上が (0, 0)、y は下向き、1 が1画素。
/// 置き場所が小さければ std::invalid_argument を投げる。
Context make_context(int width, int height, std::span<std::uint8_t> rgba);

/// このブロックで描くものを1枚にまとめ、opacity の濃さで重ねる。1 以上なら、ふつうに描くだけ。
class Layer {
public:
    Layer(CGContextRef context, double opacity);
    ~Layer();
    Layer(const Layer&) = delete;
    Layer& operator=(const Layer&) = delete;

private:
    CGContextRef context_;
    bool active_;
};

}  // namespace drawing
