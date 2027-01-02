# 3Dビュー（scripts/view3d.jl）へ、機体の動きを送る。
#
# 3Dビューは別のプロセス。描画が重くなったり落ちたりしても、飛行は止まらず、操縦アプリとの通信も遅れない。
# 送りっぱなしの UDP なので、3Dビューが動いていなくてもよいし、飛行の途中で起動してもよい。

const VIEW_PORT = 47004

"""3Dビューに送る1コマ。数値だけで、すき間の無い並び（そのままバイト列にする）。"""
struct ViewFrame
    t::Float64            # シミュの時刻 [s]
    pos_m::Vec3           # 世界座標
    vel_mps::Vec3
    quat::Vec4            # (w, x, y, z)、機体 → 世界
    thrust_g::Vec4        # 各モーターの今の推力
    state::Int64          # ファームの状態（FS_…）
end

ViewFrame(t, truth::Truth, state) =
    ViewFrame(t, truth.pos_m, truth.vel_mps, quat_from_euler_zyx(truth.angle_rad...), truth.thrust_g, state)

encode(frame::ViewFrame) = collect(reinterpret(UInt8, [frame]))

"""バイト列を1コマに戻す。長さが違えば `nothing`（シミュと3Dビューの版が違う）。"""
decode_view_frame(bytes) = length(bytes) == sizeof(ViewFrame) ? only(reinterpret(ViewFrame, bytes)) : nothing
