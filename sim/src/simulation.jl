# 時間の進め方（設計メモ 6章「シミュレータ」）。
#
# - 物理の1刻み = IMUの1サンプル（1/7519 秒。ファームの imu_sample_period_s と同じ値）。
# - 刻みごとに: 機体モデルを進める → IMUの値をIMU基板の軸に直してファームのFIFOに積む → 電池電圧をADCに渡す。
# - 8サンプルたまるたびに（ウォーターマーク16ワード＝8組）、時計を合わせてファームの1周期を呼ぶ。
# - ファームが決めたデューティは、次に変わるまで同じ値を機体モデルに加え続ける（PWMと同じ）。
#
# 1周期は advance_physics!（物理8刻み）と advance_firmware!（ファーム1周期）に分けてある。
# 決まった筋書きを回す run! は、この2つの間に操縦パケットを送る。

const SAMPLES_PER_CYCLE = 8   # FIFOのウォーターマーク 16ワード ÷ 2（ジャイロ＋加速度で1組）

# 機体の軸（x前・y左・z上）→ IMU基板の軸（x右・y前・z上）。設計メモの axis_map = {2, -1, 3} の逆向き。
#   基板x（右）= −機体y、基板y（前）= +機体x、基板z = +機体z
# ファームは imu_mount_apply で基板→機体に戻すので、ここと axis_map がそろっていれば機体の軸で一致する。
const MOUNT_BODY_TO_BOARD = @SMatrix [0.0 -1.0 0.0; 1.0 0.0 0.0; 0.0 0.0 1.0]

"""
    Simulation(model, fc = FlightComputer(); imu_mount, pwm_delay_samples = 0)

機体モデルとファームをつないだもの。`pwm_delay_samples` で「INT1からPWM更新まで」の処理時間ぶん、
デューティが効くのを遅らせられる。`imu_mount` は機体の軸 → IMU基板の軸の回転行列。
"""
mutable struct Simulation{M<:DroneModel}
    const model::M
    const fc::FlightComputer
    const imu_mount::Mat3
    const pwm_delay_samples::Int
    const dt::Float64
    sample::Int                         # 進めた刻みの数
    duty::Vec4                          # いま機体に加えているデューティ
    const pending::Vector{Tuple{Int,Vec4}}   # 遅れて効くデューティ（効き始める刻み, 値）
end

function Simulation(model::DroneModel, fc::FlightComputer = FlightComputer();
                    imu_mount::AbstractMatrix = MOUNT_BODY_TO_BOARD, pwm_delay_samples::Integer = 0)
    mount = Mat3(imu_mount)
    mount * mount' ≈ I && det(mount) ≈ 1 ||
        throw(ArgumentError("imu_mount は回転行列（直交・行列式+1）にすること。左手系は不可"))
    return Simulation(model, fc, mount, Int(pwm_delay_samples), sample_period_s(fc), 0, zeros(Vec4), Tuple{Int,Vec4}[])
end

"""シミュの中の時刻 [s]。"""
time_s(sim::Simulation) = sim.sample * sim.dt

"""機体を初期状態に戻し、ファームの電源を入れ直す。"""
function reset!(sim::Simulation; seed::Integer = 0, battery_v::Real = NaN)
    reset!(sim.model, Xoshiro(seed))
    reset!(sim.fc; battery_v = isnan(battery_v) ? battery_voltage(sim.model) : battery_v)
    sim.sample = 0
    sim.duty = zeros(Vec4)
    empty!(sim.pending)
    return sim
end

"""
物理を8刻み（ファームの1周期ぶん）進め、IMU のサンプルと電池電圧をファームに渡し、ファームの時計を合わせる。
`disturbance(t)` は外乱。`battery(t)` を渡すと、機体モデルの電圧の代わりに使う（試験用）。
"""
function advance_physics!(sim::Simulation, disturbance::D = t -> NO_DISTURBANCE, battery::B = nothing) where {D,B}
    for _ in 1:SAMPLES_PER_CYCLE
        step!(sim.model, sim.duty, sim.dt, disturbance(time_s(sim)))
        sim.sample += 1

        gyro_rps, accel_g = imu!(sim.model)
        push_imu!(sim.fc, sim.imu_mount * gyro_rps, sim.imu_mount * accel_g)
        set_battery_voltage!(sim.fc, battery === nothing ? battery_voltage(sim.model) : battery(time_s(sim)))

        while !isempty(sim.pending) && first(sim.pending)[1] <= sim.sample
            sim.duty = popfirst!(sim.pending)[2]
        end
    end
    set_time_us!(sim.fc, round(UInt64, time_s(sim) * 1e6))
    return sim
end

"""ファームを1周期回し、決まったデューティを機体に渡す。`int1 = false` は INT1 が来ない周期。周期の記録を返す。"""
function advance_firmware!(sim::Simulation, int1::Bool = true)
    again = run_cycle!(sim.fc, int1)
    for _ in 1:4                    # 読み終えてもピンが High: 待たずにすぐ読み直す（実機と同じ）
        again || break
        again = run_cycle!(sim.fc)
    end
    if sim.pwm_delay_samples > 0
        push!(sim.pending, (sim.sample + sim.pwm_delay_samples, duty(sim.fc)))
    else
        sim.duty = duty(sim.fc)
    end
    return telemetry(sim.fc)
end

# ---------------------------------------------------------------------------
# 決まった筋書きを回す
# ---------------------------------------------------------------------------

"""操縦者の入力。角度は rad、推力は1モーターあたりの g（スロットル 0..1 に直して送る）。"""
Base.@kwdef struct Controls
    arm::Bool = false           # 飛ばしたい、という意思（アームの手順は run! が演じる）
    roll_rad::Float64 = 0.0
    pitch_rad::Float64 = 0.0
    yaw_rad::Float64 = 0.0      # ファームはアーム時の値との差で目標を作る
    thrust_g::Float64 = 0.0
    estop::Bool = false         # 非常停止の旗
    takeover_pid::Bool = false
end

"""
    Scenario(duration_s, controls; disturbance, battery, setup!, link_up, int1_ok)

飛行の筋書き。時刻 [s] を受け取る関数で書く。

- `controls(t)`    … 操縦者の入力（`Controls`）
- `disturbance(t)` … 外乱（`Disturbance`）
- `battery(t)`     … 機体モデルの電圧の代わりに使う値（試験用。既定は機体モデルの電圧）
- `setup!(fc)`     … ファームの起動のあとに呼ぶ。ゲインや params を変えて比べるとき用
- `link_up(t)`     … `false` の間は操縦パケットを送らない（通信途絶の試験用）
- `int1_ok(t)`     … `false` の間は INT1 が来ない（IMU途絶の試験用。サンプルはFIFOにたまり続ける）
"""
struct Scenario{C,D,B,S,L,I}
    duration_s::Float64
    controls::C
    disturbance::D
    battery::B
    setup!::S
    link_up::L
    int1_ok::I
end

Scenario(duration_s::Real, controls; disturbance = t -> NO_DISTURBANCE, battery = nothing, setup! = fc -> nothing,
         link_up = t -> true, int1_ok = t -> true) =
    Scenario(Float64(duration_s), controls, disturbance, battery, setup!, link_up, int1_ok)

"""1周期の記録。`fc` はファームの中の値、`truth` は機体モデルの本当の値。"""
struct Record
    t::Float64
    fc::Telemetry
    truth::Truth
    battery_v::Float64       # ファームのADCに出した電圧
    cmd_thrust_g::Float64    # 操縦者が指示した推力
end

const PACKET_PERIOD_S = 0.02   # 操縦パケットの間隔（PC の通信係と同じ 50Hz）
const ARM_PRESS_S = 0.1        # アームのボタンを押す・離す時間

"""
操縦者と通信係の手順を演じ、(スロットル 0..1, 旗) を返す。

アームは 0→1 の変化で判定されるので、ボタンを 0.1秒押す・0.1秒離す、をくり返す。
飛行中に `arm = false` になったらディスアームの旗を送る。飛行・非常時降下のほかはスロットル0で送る。
"""
function packet_fields(c::Controls, t, state, full_thrust_g)
    flags = UInt32(0)
    if c.arm
        iseven(floor(Int, t / ARM_PRESS_S)) && (flags |= FLAG_ARM_REQ)
    elseif state == FS_FLIGHT
        flags |= FLAG_DISARM
    end
    c.estop && (flags |= FLAG_ESTOP)
    c.takeover_pid && (flags |= FLAG_TAKEOVER_PID)
    flying = state == FS_FLIGHT || state == FS_EMERGENCY_DESCENT
    throttle = flying && c.arm ? clamp(c.thrust_g / full_thrust_g, 0.0, 1.0) : 0.0
    return throttle, flags
end

"""筋書きを最初から最後まで回し、1周期ごとの記録（`Vector{Record}`）を返す。"""
function run!(sim::Simulation, sc::Scenario; seed::Integer = 0)
    reset!(sim; seed, battery_v = sc.battery === nothing ? NaN : sc.battery(0.0))
    sc.setup!(sim.fc)
    full_thrust_g = param(sim.fc, "airframe.throttle_full_thrust_g")

    n_cycles = round(Int, sc.duration_s / sim.dt) ÷ SAMPLES_PER_CYCLE
    log = Record[]
    sizehint!(log, n_cycles)
    state = telemetry(sim.fc).state
    controls = Controls()
    next_packet_t = 0.0

    for _ in 1:n_cycles
        advance_physics!(sim, sc.disturbance, sc.battery)
        t = time_s(sim)
        if t + 1e-9 >= next_packet_t
            next_packet_t += PACKET_PERIOD_S
            controls = sc.controls(t)
            if sc.link_up(t)
                throttle, flags = packet_fields(controls, t, state, full_thrust_g)
                send_packet!(sim.fc; controls.roll_rad, controls.pitch_rad, controls.yaw_rad, throttle, flags)
            end
        end
        tel = advance_firmware!(sim, sc.int1_ok(t))
        state = tel.state
        battery_v = sc.battery === nothing ? battery_voltage(sim.model) : sc.battery(t)
        push!(log, Record(t, tel, truth(sim.model), battery_v, controls.thrust_g))
    end
    return log
end
