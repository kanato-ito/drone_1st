#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <span>

#include "boot_timeline.hpp"
#include "instruments.hpp"
#include "kitty.hpp"
#include "layout.hpp"

/// 起動画面のロゴ。'#' が1つのドット。名前「DRONE C」は仮で、変えるときはこの表だけを書きかえる。
inline constexpr int kLogoColumns = 52;
inline constexpr int kLogoRows = 11;
inline constexpr std::array<const char*, kLogoRows> kLogo = {
    ".###...###..........................................",  //
    "#...#.#...#.........................................",  //
    "#.#.#.#.#.#...####..####...###..#...#.#####.....###.",  //
    "#..##.##..#...#...#.#...#.#...#.#...#.#........#...#",  //
    ".#########....#...#.#...#.#...#.##..#.#........#....",  //
    "....###.......#...#.####..#...#.#.#.#.####.....#....",  //
    ".#########....#...#.#.#...#...#.#..##.#........#....",  //
    "#..##.##..#...#...#.#..#..#...#.#...#.#........#...#",  //
    "#.#.#.#.#.#...####..#...#..###..#...#.#####.....###.",  //
    "#...#.#...#.........................................",  //
    ".###...###..........................................",
};

/// 絵の中の四角 [画素]。左上が (0, 0)、y は下向き。
struct PixelRect {
    double x = 0, y = 0, width = 0, height = 0;
};

/// 起動画面の絵の置き場所と、その中の部品の場所
struct BootPicture {
    kitty::Placement place;  ///< 端末の中の場所（文字の単位）
    int width_px = 0;
    int height_px = 0;
    PixelRect logo;                        ///< 起動中のロゴ
    std::optional<PixelRect> instruments;  ///< 計器の行き先。起動中は無い

    std::size_t bytes() const { return static_cast<std::size_t>(width_px) * static_cast<std::size_t>(height_px) * 4; }
    /// 水平線の高さ（計器の中心線）
    double horizon_y() const;
};

/// 起動中はロゴの範囲だけ、切り替わりの間はロゴの上から計器の下までを、1枚の絵にする。
/// instruments は、Flight の画面で計器の絵が置かれる場所。
BootPicture boot_picture(const TerminalSize& terminal, const BootLayout& layout,
                         const std::optional<kitty::Placement>& instruments);

/// 起動画面の絵を描く：光が走るロゴ → つぶれて線になる → 水平線になって姿勢計が開く。
/// 描かないところは透明のままなので、下の文字が見える。
class BootPainter {
public:
    /// seconds は起動してからの時間（光の動きに使う）。
    void paint(const BootPicture& picture, const BootFrame& frame, bool glint, double seconds,
               const std::optional<Telemetry>& telemetry, const Limits& limits, std::span<std::uint8_t> rgba) const;

private:
    InstrumentPainter instruments_;
};
