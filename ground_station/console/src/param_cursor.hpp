#pragma once

#include <cstdint>
#include <vector>

/// Params の画面で、選んでいる欄。PID の表では上下左右に、一覧では上下に動く。
/// 左右は行をまたぐ：右端で右なら次の行の左端、左端で左なら前の行の右端（最初と最後の欄では止まる）。
class ParamCursor {
public:
    enum class Move { up, down, left, right };

    std::uint16_t id() const { return id_; }

    /// side_by_side：外側と内側の PID の表が、左右に並んでいるか（そうでなければ上下）。
    void move(Move direction, bool side_by_side);

private:
    void move_row(int step, bool side_by_side);
    void move_column(int step, bool side_by_side);

    std::uint16_t id_ = 1;  ///< 始めは左上（外側 roll の kp）
    std::size_t column_ = 0;  ///< 一覧を通って表に戻ったときに、元の列に戻るために覚えておく
};
