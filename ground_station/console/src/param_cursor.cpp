#include "param_cursor.hpp"

#include <algorithm>

#include "param_table.hpp"

namespace {

/// 画面の1行にある欄の番号。左から順
using Row = std::vector<std::uint16_t>;

void add_pid_columns(Row& row, PidLoop loop, int term) {
    for (int axis = 0; axis < kPidAxes; ++axis) row.push_back(pid_id(loop, axis, term));
}

std::vector<Row> make_rows(bool side_by_side) {
    std::vector<Row> rows;
    for (const PidLoop loop : {PidLoop::angle, PidLoop::rate}) {
        if (side_by_side && loop == PidLoop::rate) break;  // 外側の行に、もう入れてある
        for (int term = 0; term < kPidTerms; ++term) {
            Row row;
            add_pid_columns(row, loop, term);
            if (side_by_side) add_pid_columns(row, PidLoop::rate, term);
            rows.push_back(row);
        }
    }
    for (const ParamDef& def : all_params()) {
        if (def.id >= kPidIEnable) rows.push_back({def.id});  // これより前は、すべて PID の表の中
    }
    return rows;
}

std::size_t moved(std::size_t index, int step, std::size_t size) {
    return static_cast<std::size_t>(std::clamp<long>(static_cast<long>(index) + step, 0, static_cast<long>(size) - 1));
}

/// id がある行の番号
std::size_t row_of(const std::vector<Row>& rows, std::uint16_t id) {
    const auto found = std::ranges::find_if(rows, [id](const Row& row) { return std::ranges::find(row, id) != row.end(); });
    return static_cast<std::size_t>(found - rows.begin());
}

/// id が、行の左から何番目か
std::size_t column_of(const Row& row, std::uint16_t id) {
    return static_cast<std::size_t>(std::ranges::find(row, id) - row.begin());
}

}  // namespace

void ParamCursor::move(Move direction, bool side_by_side) {
    switch (direction) {
        case Move::up: return move_row(-1, side_by_side);
        case Move::down: return move_row(+1, side_by_side);
        case Move::left: return move_column(-1, side_by_side);
        case Move::right: return move_column(+1, side_by_side);
    }
}

void ParamCursor::move_row(int step, bool side_by_side) {
    const auto rows = make_rows(side_by_side);
    const Row& row = rows[moved(row_of(rows, id_), step, rows.size())];
    id_ = row[std::min(column_, row.size() - 1)];
}

void ParamCursor::move_column(int step, bool side_by_side) {
    const auto rows = make_rows(side_by_side);
    const std::size_t here = row_of(rows, id_);
    const bool at_edge = id_ == (step > 0 ? rows[here].back() : rows[here].front());
    if (!at_edge) {
        column_ = moved(column_of(rows[here], id_), step, rows[here].size());
        id_ = rows[here][column_];
        return;
    }
    const std::size_t next = moved(here, step, rows.size());
    if (next == here) return;  // 最初か最後の欄
    column_ = step > 0 ? 0 : rows[next].size() - 1;
    id_ = rows[next][column_];
}
