# シミュの機体を3Dで見る。fly.jl とは別のターミナルで動かす（どちらが先でもよい）。使い方は sim/README.md。
#   julia --project=sim/scripts sim/scripts/view3d.jl
using DroneSim, GLMakie, Printf, Sockets
using LinearAlgebra: norm
using DroneSim: Vec3, Vec4, VIEW_PORT, ViewFrame, decode_view_frame, state_name

include("japanese_font.jl")

const TRAIL_S = 10.0              # 通った跡を残す長さ
const SILENT_S = 1.0              # これだけ何も届かなければ「待っています」と出す
const CENTER_HEIGHT_M = 0.011     # シミュの床は重心の高さ 0。絵の機体の底（電池とモーターの下端）が床に着くよう持ち上げる
const ARROW_M_PER_G = 0.005       # 推力の矢印の長さ（ホバリングの 15g で 7.5cm）
const FLOOR_HALF_M = 10

const BACKGROUND = RGBf(0.05, 0.07, 0.11)
const TEXT_COLOR = RGBf(0.80, 0.88, 0.97)
const FRONT_COLOR, REAR_COLOR = RGBf(1.0, 0.55, 0.15), RGBf(0.35, 0.60, 0.95)   # 前のプロペラは橙、後ろは青

# ---------------------------------------------------------------------------
# 絵の部品（機体座標 [m]、x前・y左・z上。寸法は src/vehicle.jl の慣性モーメントの注記と同じ）
# ---------------------------------------------------------------------------

box(center, size) = Rect3f(Point3f(center .- size ./ 2), Vec3f(size))
cylinder(x, y, z0, z1, r) = Makie.GeometryBasics.Cylinder(Point3f(x, y, z0), Point3f(x, y, z1), Float32(r))

"""機体の部品を描き、一緒に動かすものの一覧を返す。"""
function draw_drone!(scene)
    body = DroneSim.BodyParams()
    motors = collect(zip(body.motor_x_m, body.motor_y_m))
    parts = []
    part!(shape, color; kw...) = push!(parts, mesh!(scene, shape; color, kw...))

    part!(box((0, 0, 0), (0.062, 0.062, 0.0016)), RGBf(0.10, 0.42, 0.28))              # 基板
    for (x, y) in motors
        front = x > 0
        arm = [Point3f(0.6x, 0.6y, 0), Point3f(x, y, 0)]
        push!(parts, linesegments!(scene, arm; color = RGBf(0.10, 0.42, 0.28), linewidth = 7))
        part!(cylinder(x, y, -0.0098, 0.0102, 0.00425), RGBf(0.75, 0.77, 0.80))         # モーター
        part!(cylinder(x, y, 0.0153, 0.0163, 0.0325), (front ? FRONT_COLOR : REAR_COLOR, 0.45); transparency = true)
    end
    part!(box((0, 0, 0.004), (0.051, 0.021, 0.004)), RGBf(0.20, 0.65, 0.40))           # Pico
    part!(box((0, 0, -0.0046), (0.061, 0.015, 0.0075)), RGBf(0.25, 0.27, 0.32))        # 電池
    part!(cylinder(0.031, 0, 0.0008, 0.005, 0.004), FRONT_COLOR)                       # 前の目印

    # 推力の矢印（プロペラの中心から上へ。長さが今の推力）
    thrust_lines = Observable(fill(Point3f(0), 8))
    push!(parts, linesegments!(scene, thrust_lines; color = RGBf(1.0, 0.9, 0.3), linewidth = 4))
    show_thrust!(thrust_g) = thrust_lines[] = reduce(vcat,
        [[Point3f(x, y, 0.017), Point3f(x, y, 0.017 + ARROW_M_PER_G * g)] for ((x, y), g) in zip(motors, thrust_g)])
    return parts, show_thrust!
end

"""床の目盛り。細い線が 10cm、太い線が 1m ごと。離陸した場所に、前（橙）と左（青）の線。目盛りの線を返す。"""
function draw_floor!(scene)
    grid(range, half) = [p for v in range for p in (Point3f(v, -half, 0), Point3f(v, half, 0), Point3f(-half, v, 0), Point3f(half, v, 0))]
    fine = linesegments!(scene, grid((i / 10 for i in -30:30 if i % 10 != 0), 3); color = (RGBf(0.35, 0.45, 0.60), 0.35), linewidth = 1)
    coarse = linesegments!(scene, grid(-FLOOR_HALF_M:FLOOR_HALF_M, FLOOR_HALF_M); color = RGBf(0.30, 0.40, 0.55), linewidth = 2)
    lines!(scene, [Point3f(0, 0, 0.001), Point3f(0.3, 0, 0.001)]; color = FRONT_COLOR, linewidth = 4)
    lines!(scene, [Point3f(0, 0, 0.001), Point3f(0, 0.3, 0.001)]; color = REAR_COLOR, linewidth = 4)
    return [fine, coarse]
end

"""
高さの目盛り。機体の右横に、床からの高さを 10cm ごとの線で出す（50cm ごとに長い線と数字）。目盛りは動かず、機体の高さを指す
橙の線が上下する。高さ [m]・機体の位置・機首の向きを渡すと描き直す関数を返す。
"""
function draw_height_scale!(scene)
    ticks, pointer = Observable(Point3f[]), Observable(Point3f[])
    labels = Observable([("", Point3f(0))])
    linesegments!(scene, ticks; color = (TEXT_COLOR, 0.8), linewidth = 2)
    linesegments!(scene, pointer; color = FRONT_COLOR, linewidth = 4)
    text!(scene, labels; color = TEXT_COLOR, fontsize = 15, align = (:left, :center), offset = (6, 0))
    return function (height, pos, heading)
        right = Vec3(heading[2], -heading[1], 0)
        at(h, side) = Point3f(Vec3(pos[1], pos[2], h + CENTER_HEIGHT_M) + side * right)
        steps = max(0, ceil(Int, 10height) - 5):floor(Int, 10height)+5        # 機体の上下 50cm
        lines = [at(first(steps) / 10, 0.11), at(last(steps) / 10, 0.11)]
        foreach(k -> push!(lines, at(k / 10, 0.11), at(k / 10, k % 5 == 0 ? 0.135 : 0.12)), steps)
        ticks[] = lines
        pointer[] = [at(height, 0.085), at(height, 0.11)]
        labels[] = [(@sprintf("%.1f m", k / 10), at(k / 10, 0.135)) for k in steps if k % 5 == 0]
    end
end

# ---------------------------------------------------------------------------
# 視点
# ---------------------------------------------------------------------------

const VIEW_NAMES = (chase = "後ろから追う", pilot = "操縦者の位置から", free = "自由")
# カメラは機体を少し遅れて追う。ぴったり付いていくと、機体が上がっても横へ動いても画面の同じ所に止まって見え、
# 操縦への反応が鈍く感じられる。
const FOLLOW_TAU_S = 0.6          # 追いつく時定数
const FOLLOW_MAX_OFFSET = 0.2     # 機体が画面の中心から離れる上限（目からの距離に対する比。画面の外には出ない）
const PILOT_EYE = Vec3(-1.5, 0, 1.2)      # 離陸した場所の 1.5m 後ろ、目の高さ 1.2m

"""
視点 `mode` の、目の位置・見る先・画角 [deg]。`focus` は追っている点（`update_focus!`）、`heading` は機首の向き
（水平の単位ベクトル）。
"""
function camera_for(mode, focus, heading)
    mode === :pilot && return PILOT_EYE, focus, 30.0      # 遠くの小さい機体が見えるよう、画角を狭くする
    return focus - 0.45heading + Vec3(0, 0, 0.25), focus + 0.05heading, 50.0
end

"""機首の向き（ヨーだけ）。"""
function heading_of(quat)
    yaw = DroneSim.euler_zyx(quat)[3]
    return Vec3(cos(yaw), sin(yaw), 0)
end

"""傾き（機体の上向きと真上の角度）[deg]。"""
tilt_deg(quat) = acosd(clamp(DroneSim.rotation(quat)[3, 3], -1, 1))

# ---------------------------------------------------------------------------
# 画面
# ---------------------------------------------------------------------------

mutable struct View3D
    const figure::Figure
    const scene::Scene
    const floor_lines::Vector
    const parts::Vector
    const show_thrust!::Function
    const show_height!::Function
    const shadow::Plot                            # 真下の影
    const plumb::Observable{Vector{Point3f}}      # 機体から床への線（高さの目安）
    const trail::Observable{Vector{Point3f}}
    const trail_times::Vector{Float64}
    const status::Observable{String}
    const readings::Observable{String}
    mode::Symbol
    follower::Vec3        # 機体を遅れて追う点
    focus::Vec3           # カメラが見ている点
    last_t::Float64
end

function View3D()
    use_japanese_font()
    figure = Figure(size = (1100, 750), backgroundcolor = BACKGROUND, figure_padding = 0)
    lscene = LScene(figure[1, 1]; show_axis = false, scenekw = (; backgroundcolor = BACKGROUND, clear = true))
    scene = lscene.scene
    # 映す範囲は、見る先までの距離の 0.05〜100 倍（近くの小さい機体から床の端まで）。マウスは Makie の標準の操作
    cam3d!(scene; near = 0.05, far = 100, clipping_mode = :view_relative, center = false)

    plumb, trail = Observable(Point3f[]), Observable(Point3f[])
    floor_lines = draw_floor!(scene)
    shadow = mesh!(scene, Circle(Point2f(0), 0.08f0); color = (:black, 0.55), shading = NoShading, transparency = true)
    lines!(scene, plumb; color = (TEXT_COLOR, 0.5), linewidth = 1.5)
    lines!(scene, trail; color = (RGBf(0.45, 0.85, 1.0), 0.7), linewidth = 2)
    parts, show_thrust! = draw_drone!(scene)
    show_height! = draw_height_scale!(scene)

    status, readings = Observable(""), Observable("")
    Label(figure[1, 1], status; color = TEXT_COLOR, fontsize = 20, halign = :left, valign = :top, justification = :left,
          padding = (16, 0, 0, 14), tellwidth = false, tellheight = false)
    Label(figure[1, 1], readings; color = TEXT_COLOR, fontsize = 18, halign = :left, valign = :bottom, justification = :left,
          padding = (16, 0, 14, 0), tellwidth = false, tellheight = false)

    view = View3D(figure, scene, floor_lines, parts, show_thrust!, show_height!, shadow, plumb, trail, Float64[], status, readings,
                  :chase, zeros(Vec3), zeros(Vec3), Inf)
    on(events(figure).keyboardbutton) do event
        event.action == Keyboard.press || return
        event.key == Keyboard._1 && (view.mode = :chase)
        event.key == Keyboard._2 && (view.mode = :pilot)
        event.key == Keyboard._3 && (view.mode = :free)
    end
    # マウスで動かし始めたら、いまの視点のまま自由に切り替える
    on(event -> event.action == Mouse.press && (view.mode = :free), events(figure).mousebutton; priority = 10)
    on(_ -> (view.mode = :free; Consume(false)), events(figure).scroll; priority = 10)
    return view
end

"""届いた1コマを絵に反映する。"""
function show!(view::View3D, frame::ViewFrame)
    pos = frame.pos_m + Vec3(0, 0, CENTER_HEIGHT_M)
    floor_pos = Vec3(pos[1], pos[2], 0.002)
    w, x, y, z = frame.quat
    for part in view.parts
        translate!(part, pos...)
        rotate!(part, Quaternionf(x, y, z, w))
    end
    heading = heading_of(frame.quat)
    view.show_thrust!(frame.thrust_g)
    view.show_height!(frame.pos_m[3], pos, heading)
    translate!(view.shadow, floor_pos...)
    foreach(l -> translate!(l, round(pos[1]), round(pos[2]), 0), view.floor_lines)   # 1m 単位でついていく（床に端が無いように見える）
    view.plumb[] = [Point3f(pos), Point3f(floor_pos)]

    # 通った跡。電源を入れ直すと時刻が戻るので、そこで消す
    times, trail = view.trail_times, view.trail[]
    isempty(times) || frame.t >= last(times) || (empty!(times); empty!(trail))
    push!(times, frame.t)
    push!(trail, Point3f(pos))
    old = searchsortedfirst(times, frame.t - TRAIL_S) - 1
    deleteat!(times, 1:old)
    deleteat!(trail, 1:old)
    notify(view.trail)

    move_camera!(view, update_focus!(view, pos, frame.t), heading)
    view.status[] = @sprintf("%s   %.1f s\n視点: %s", state_name(frame.state), frame.t, VIEW_NAMES[view.mode])
    view.readings[] = @sprintf("高さ %.2f m   上下 %+.2f m/s   水平の速さ %.2f m/s   傾き %.0f°\n1 後ろから追う   2 操縦者の位置から   3 自由（ドラッグで回す、ホイールで寄る）",
                               frame.pos_m[3], frame.vel_mps[3], hypot(frame.vel_mps[1], frame.vel_mps[2]), tilt_deg(frame.quat))
    return
end

"""カメラが見る点を進め、前からの動きを返す。機体を遅れて追い、離れすぎないように抑える。"""
function update_focus!(view::View3D, pos, t)
    before = view.focus
    dt = t - view.last_t
    view.last_t = t
    if dt < 0                   # 始めと、電源の入れ直し
        view.follower = pos
    else
        view.follower += (pos - view.follower) * (1 - exp(-dt / FOLLOW_TAU_S))
    end
    camera = cameracontrols(view.scene)
    limit = FOLLOW_MAX_OFFSET * norm(camera.eyeposition[] - camera.lookat[])
    offset = pos - view.follower
    view.focus = pos - offset / hypot(1, norm(offset) / limit)      # 小さいうちはそのまま、大きくなると limit に近づく
    return view.focus - before
end

function move_camera!(view::View3D, moved, heading)
    camera = cameracontrols(view.scene)
    if view.mode === :free      # 人が決めた向きと距離のまま、ついていく
        update_cam!(view.scene, camera, camera.eyeposition[] + moved, camera.lookat[] + moved, camera.upvector[])
    else
        eye, target, camera.fov[] = camera_for(view.mode, view.focus, heading)
        update_cam!(view.scene, camera, Vec3d(eye), Vec3d(target), Vec3d(0, 0, 1))
    end
    return
end

"""受け皿に届いたバイト列のうち、いちばん新しいものだけを残して返す（無ければ `nothing`）。"""
function take_latest!(packets::Channel)
    latest = nothing
    while isready(packets)
        latest = take!(packets)
    end
    return latest
end

function run_view()
    socket = UDPSocket()
    bind(socket, ip"127.0.0.1", VIEW_PORT) || error("UDP $VIEW_PORT 番が使われています。別の3Dビューが開いていれば閉じてください")
    packets = Channel{Vector{UInt8}}(Inf)
    errormonitor(@async try
        while true
            put!(packets, recv(socket))
        end
    catch
        isopen(socket) && rethrow()
    end)

    view = View3D()
    show!(view, ViewFrame(0, zeros(Vec3), zeros(Vec3), Vec4(1, 0, 0, 0), zeros(Vec4), 0))
    screen = display(GLMakie.Screen(; title = "シミュの3Dビュー"), view.figure)
    received_at = -Inf
    try
        while isopen(screen)
            bytes = take_latest!(packets)
            if bytes !== nothing
                frame = decode_view_frame(bytes)
                frame === nothing && error("シミュと3Dビューの版が違います。両方を起動し直してください")
                show!(view, frame)
                received_at = time()
            elseif time() - received_at > SILENT_S
                view.status[] = "シミュを待っています（別のターミナルで sim/scripts/fly.jl を動かす）"
            end
            sleep(1 / 120)
        end
    finally
        close(socket)
        close(screen)
    end
end

abspath(PROGRAM_FILE) == (@__FILE__) && run_view()     # 窓を閉じるか Ctrl+C で終わる
