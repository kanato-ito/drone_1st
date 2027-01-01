# ターミナルに出す、高さと位置の表示。機体のログには高さと位置が入っていないので、操縦アプリには出せない。
# 左が高さの目盛り、右が真上から見た床（上が始めの機首の向き）。

const MAP_COLUMNS, MAP_ROWS = 41, 21          # 奇数（真ん中が離陸した場所）
const MAP_METERS_PER_ROW = 0.2                # 文字は縦長なので、横は1文字でこの半分
const ALTITUDE_METERS_PER_ROW = 0.1
const HEADING_ARROWS = ('↑', '↖', '←', '↙', '↓', '↘', '→', '↗')   # ヨー 0°, 45°, …（反時計回りが＋）

"""高さ `z` [m] の目盛り（上から `MAP_ROWS` 行）。●が今の高さ、上に出たら ▲。"""
function altitude_gauge(z)
    row = MAP_ROWS - round(Int, z / ALTITUDE_METERS_PER_ROW)
    return map(1:MAP_ROWS) do i
        height = (MAP_ROWS - i) * ALTITUDE_METERS_PER_ROW
        scale = i % 5 == MAP_ROWS % 5 ? @sprintf("%4.1f ┤", height) : "     │"
        mark = i == max(row, 1) ? (row < 1 ? '▲' : '●') : i > row ? '┃' : ' '
        return scale * mark
    end
end

"""真上から見た位置。矢印が機体と機首の向き、+ が離陸した場所。外に出たら端に出す。"""
function floor_map(pos_m, yaw_rad)
    grid = fill(' ', MAP_ROWS, MAP_COLUMNS)
    center_row, center_col = (MAP_ROWS + 1) ÷ 2, (MAP_COLUMNS + 1) ÷ 2
    for row in 1:MAP_ROWS, col in 1:MAP_COLUMNS          # 1m ごとの点
        (row - center_row) % 5 == 0 && (col - center_col) % 10 == 0 && (grid[row, col] = '·')
    end
    grid[center_row, center_col] = '+'
    # 世界座標は x が始めの機首の向き（画面の上）、y が左
    row = clamp(center_row - round(Int, pos_m[1] / MAP_METERS_PER_ROW), 1, MAP_ROWS)
    col = clamp(center_col - round(Int, pos_m[2] / (MAP_METERS_PER_ROW / 2)), 1, MAP_COLUMNS)
    grid[row, col] = HEADING_ARROWS[mod(round(Int, yaw_rad / (π / 4)), 8)+1]
    return [String(grid[i, :]) for i in 1:MAP_ROWS]
end

"""1画面ぶんの文字。`hover_g` は浮くのに要る推力、`app_connected` は操縦アプリからパケットが来ているか。"""
function flight_view(truth::Truth, tel::Telemetry, t, hover_g, app_connected::Bool)
    x, y, z = truth.pos_m
    status = !app_connected ? "操縦アプリを待っています（Settings の画面で IP を 127.0.0.1 にする）" :
             tel.state == FS_EMERGENCY_STOP ? "非常停止。アプリで c を押して旗を下ろしてから、ここで Enter（電源の入れ直し）" : ""
    lines = [
        @sprintf("状態 %s   時刻 %.1f s", state_name(tel.state), t),
        @sprintf("高さ %5.2f m   上下 %+5.2f m/s   水平の速さ %4.2f m/s", z, truth.vel_mps[3], hypot(truth.vel_mps[1], truth.vel_mps[2])),
        @sprintf("前へ %+5.2f m   左へ %+5.2f m   目標推力 %4.1f g（浮くのは約 %.1f g）", x, y, tel.target_thrust_g, hover_g),
        status,
        "  高さ [m]     真上から見た床（点は1mごと、上が始めの前）",
    ]
    append!(lines, altitude_gauge(z) .* "    " .* floor_map(truth.pos_m, truth.angle_rad[3]))
    push!(lines, "Enter: 電源の入れ直し（始めの位置に戻る）   Ctrl+C: 終わる")
    return lines
end

"""前の画面に重ねて描く（画面を消さないので、ちらつかない）。"""
function draw(io::IO, lines)
    print(io, "\e[H", join(lines, "\e[K\n"), "\e[K\n\e[J")
end
