#pragma once

#include <ftxui/dom/elements.hpp>

/// 文字と背景を薄くする飾り。opacity は 0（見えない）〜1（そのまま）。
/// 端末の文字は透けないので、画面の背景の色と混ぜて薄く見せる。0 なら何も書かない。
ftxui::Decorator faded(double opacity);
