# ファーム（libfcsim）を呼ぶ薄い包み。C側の関数の説明は sim/c/fcsim.h にある。
#
# ファームの状態は静的変数1組なので、1プロセスで同時に動かせる FlightComputer は1つだけ
# （2つ作っても、中身は同じ1台を指す）。並列に回すときはプロセスを分ける。

# ---- C の enum と同じ番号 ----

# flight_state.h の flight_state_t
const FS_BOOT, FS_WAIT_COMM, FS_STANDBY, FS_FLIGHT, FS_EMERGENCY_DESCENT, FS_EMERGENCY_STOP = Int32.(0:5)
const STATE_NAMES = ("起動", "通信待機", "飛行指示待機", "飛行", "非常時降下", "非常停止")
state_name(state::Integer) = STATE_NAMES[state+1]

# estop_reason_t
const ESTOP_NONE, ESTOP_IMU_INIT_FAIL, ESTOP_WDT_REBOOT, ESTOP_IMU_TIMEOUT, ESTOP_TILT_EXCEEDED,
ESTOP_OPERATOR, ESTOP_DESCENT_LANDED, ESTOP_DESCENT_TIMEOUT, ESTOP_INTERNAL_ERROR = Int32.(0:8)

# descent_reason_t
const DESCENT_NONE, DESCENT_COMM_LOST, DESCENT_BATTERY_LOW = Int32.(0:2)

# control_packet.h の CTRL_FLAG_*
const FLAG_ARM_REQ, FLAG_DISARM, FLAG_ESTOP, FLAG_TAKEOVER_PID = UInt32.((1, 2, 4, 8))

# PID の段（fcsim_set_pid_gains の stage）
const PID_ANGLE, PID_RATE = Int32.((0, 1))

"""
`fcsim.h` の `fcsim_telemetry_t` と同じ並び。片方を変えたらもう片方も直す
（大きさが違えば `FlightComputer()` がエラーにする）。
"""
struct Telemetry
    state::Int32
    estop_reason::Int32
    descent_reason::Int32
    armed::Int32
    tripped::Int32
    motors_on::Int32
    still::Int32
    bias_ready::Int32
    batch_count::Int32
    batt_low::Int32
    int1_stuck::Int32
    int1_pending::Int32
    no_sample_count::UInt32
    imu_fail_count::UInt32
    cycle::UInt32
    angle_rad::SVector{3,Float32}
    rate_rps::SVector{3,Float32}
    accel_g::SVector{3,Float32}
    bias_rps::SVector{3,Float32}
    target_rad::SVector{3,Float32}
    target_thrust_g::Float32
    rate_target_rps::SVector{3,Float32}
    out_thrust_g::Float32
    out_torque_g::SVector{3,Float32}
    rate_integ_g::SVector{3,Float32}
    motor_g::SVector{4,Float32}
    mix_saturated::Int32
    mix_yaw_scale::Float32
    mix_shift_g::Float32
    mix_rp_scale::Float32
    batt_v::Float32
    batt_raw_v::Float32
    duty::SVector{4,Float32}
end

"""libfcsim の関数の住所。フィールド名に `fcsim_` を付けたものが C の関数名。"""
struct FcsimFunctions
    init::Ptr{Cvoid}
    step::Ptr{Cvoid}
    get_telemetry::Ptr{Cvoid}
    telemetry_size::Ptr{Cvoid}
    imu_push::Ptr{Cvoid}
    imu_pending::Ptr{Cvoid}
    imu_sample_period_s::Ptr{Cvoid}
    imu_fail_reads::Ptr{Cvoid}
    set_int1_pin_high::Ptr{Cvoid}
    set_time_us::Ptr{Cvoid}
    set_batt_voltage::Ptr{Cvoid}
    get_duty::Ptr{Cvoid}
    wdt_feed_count::Ptr{Cvoid}
    wdt_timeout_ms::Ptr{Cvoid}
    send_packet::Ptr{Cvoid}
    set_pid_gains::Ptr{Cvoid}
    get_pid_gains::Ptr{Cvoid}
    set_mixer_sign::Ptr{Cvoid}
    get_mixer_sign::Ptr{Cvoid}
    set_param::Ptr{Cvoid}
    get_param::Ptr{Cvoid}
    udp_receive::Ptr{Cvoid}
    udp_log::Ptr{Cvoid}
    tcp_receive::Ptr{Cvoid}
    tcp_reply::Ptr{Cvoid}
end

FcsimFunctions(handle::Ptr{Cvoid}) =
    FcsimFunctions((dlsym(handle, Symbol(:fcsim_, name)) for name in fieldnames(FcsimFunctions))...)

"""ライブラリの場所。環境変数 `FCSIM_LIB` があればそれ、無ければ `sim/build/`。"""
default_lib_path() =
    get(ENV, "FCSIM_LIB", joinpath(dirname(@__DIR__), "build", "libfcsim." * Libdl.dlext))

"""
    FlightComputer(path = default_lib_path())

PC上のファーム1台ぶん。作ると電源を入れた状態（params は既定値）になる。
"""
struct FlightComputer
    c::FcsimFunctions
    telemetry_buffer::Base.RefValue{Telemetry}   # 毎周期の読み出しでメモリを確保しないための置き場
    duty_buffer::Base.RefValue{SVector{4,Float32}}

    function FlightComputer(path::AbstractString = default_lib_path())
        isfile(path) || error("""
            $path がありません。先にビルドしてください:
              cmake -S sim -B sim/build -DCMAKE_BUILD_TYPE=Release && cmake --build sim/build""")
        c = FcsimFunctions(dlopen(path))
        c_size = @ccall $(c.telemetry_size)()::Int32
        c_size == sizeof(Telemetry) ||
            error("fcsim_telemetry_t（$c_size B）と Telemetry（$(sizeof(Telemetry)) B）の並びが食い違っています（fcsim.h と firmware.jl）")
        fc = new(c, Ref{Telemetry}(), Ref(zero(SVector{4,Float32})))
        reset!(fc)
        return fc
    end
end

# ---- 起動と1周期 ----

"""電源を入れ直す（params も既定値に戻る）。`battery_v` は起動時に電池ADCに出ている電圧。"""
function reset!(fc::FlightComputer; battery_v::Real = 3.8)
    rc = @ccall $(fc.c.init)(battery_v::Cfloat)::Int32
    rc == 0 || error("fcsim_init が失敗しました ($rc)")
    return fc
end

"""
1周期回す（本物の `control_loop_run_once` を1回）。`int1 = false` は INT1 が来ない周期（IMU途絶）。
`true` が返ったら、読み終えても INT1 ピンが High（すぐもう一度回す）。
"""
run_cycle!(fc::FlightComputer, int1::Bool = true) = (@ccall $(fc.c.step)(int1::Int32)::Int32) != 0

"""直近の周期の記録。"""
function telemetry(fc::FlightComputer)
    @ccall $(fc.c.get_telemetry)(fc.telemetry_buffer::Ref{Telemetry})::Cvoid
    return fc.telemetry_buffer[]
end

# ---- ポートの偽物 ----

sample_period_s(fc::FlightComputer) = Float64(@ccall $(fc.c.imu_sample_period_s)()::Cfloat)

"""IMU のサンプルを1つ積む。軸は IMU基板の軸、単位は rad/s と g。"""
function push_imu!(fc::FlightComputer, gyro_rps, accel_g)
    gyro = Ref(SVector{3,Float32}(gyro_rps))
    accel = Ref(SVector{3,Float32}(accel_g))
    @ccall $(fc.c.imu_push)(gyro::Ref{SVector{3,Float32}}, accel::Ref{SVector{3,Float32}})::Cvoid
end

imu_pending(fc::FlightComputer) = @ccall $(fc.c.imu_pending)()::Int32
set_time_us!(fc::FlightComputer, now_us::Integer) = @ccall $(fc.c.set_time_us)(now_us::UInt64)::Cvoid
set_battery_voltage!(fc::FlightComputer, volts::Real) = @ccall $(fc.c.set_batt_voltage)(volts::Cfloat)::Cvoid

"""ファームが最後に PWM へ出したデューティ（M1..M4、0..1）。"""
function duty(fc::FlightComputer)
    @ccall $(fc.c.get_duty)(fc.duty_buffer::Ref{SVector{4,Float32}})::Cvoid
    return Vec4(fc.duty_buffer[])
end

wdt_feed_count(fc::FlightComputer) = @ccall $(fc.c.wdt_feed_count)()::UInt32
wdt_timeout_ms(fc::FlightComputer) = @ccall $(fc.c.wdt_timeout_ms)()::UInt32

"""試験用: INT1 ピンを High のままにする（張り付き）。"""
set_int1_pin_high!(fc::FlightComputer, high::Bool) = @ccall $(fc.c.set_int1_pin_high)(high::Int32)::Cvoid

"""試験用: 次の `n` 回の FIFO 読み出しを SPI の失敗にする。"""
fail_imu_reads!(fc::FlightComputer, n::Integer) = @ccall $(fc.c.imu_fail_reads)(n::UInt32)::Cvoid

# ---- コア1の役（操縦パケット → メールボックス、旗） ----

"""操縦パケットを1つ受けたことにする。`throttle` は 0..1、`flags` は `FLAG_*`。"""
function send_packet!(fc::FlightComputer; roll_rad::Real = 0, pitch_rad::Real = 0, yaw_rad::Real = 0,
                      throttle::Real = 0, flags::Integer = 0)
    @ccall $(fc.c.send_packet)(roll_rad::Cfloat, pitch_rad::Cfloat, yaw_rad::Cfloat, throttle::Cfloat,
                               flags::UInt32)::Cvoid
end

# ---- 操縦アプリとの通信（バイト列 ⇄ ファームのキュー。ソケットは ground_link.jl） ----

const UDP_CONTROL, UDP_WATCH = Int32.((1, 3))

"""UDP で受けた1パケットをファームに渡す。種類（`UDP_CONTROL` か `UDP_WATCH`）を返す。不正なら 0。"""
udp_receive!(fc::FlightComputer, packet::Vector{UInt8}) =
    @ccall $(fc.c.udp_receive)(packet::Ptr{UInt8}, length(packet)::Int32)::Int32

"""送るログのパケットを `buffer` に詰め、長さを返す。まだたまっていなければ 0。"""
udp_log!(fc::FlightComputer, buffer::Vector{UInt8}) =
    @ccall $(fc.c.udp_log)(buffer::Ptr{UInt8}, length(buffer)::Int32)::Int32

"""設定TCPで受けたバイト列の先頭の1フレームをファームに渡し、使ったバイト数を返す。0 なら次の周期にもう一度、-1 なら不正。"""
tcp_receive!(fc::FlightComputer, bytes::Vector{UInt8}) =
    @ccall $(fc.c.tcp_receive)(bytes::Ptr{UInt8}, length(bytes)::Int32)::Int32

"""設定TCPの返信を1つ `buffer` に詰め、長さを返す。無ければ 0。"""
tcp_reply!(fc::FlightComputer, buffer::Vector{UInt8}) =
    @ccall $(fc.c.tcp_reply)(buffer::Ptr{UInt8}, length(buffer)::Int32)::Int32

# ---- パラメータ ----

"""
PID の1軸のゲインを変える。`stage` は `PID_ANGLE` か `PID_RATE`、`axis` は 1..3（roll, pitch, yaw）。
ファームの `params_validate` に通らなければ、変えずに `ArgumentError`。
"""
function set_pid_gains!(fc::FlightComputer, stage::Integer, axis::Integer; kp, ki, kd, i_limit, out_limit, d_lpf_hz)
    g = Float32[kp, ki, kd, i_limit, out_limit, d_lpf_hz]
    rc = @ccall $(fc.c.set_pid_gains)(stage::Int32, (axis - 1)::Int32, g::Ptr{Cfloat})::Int32
    rc == 0 || throw(ArgumentError("ゲインが params_validate に通りません（負の値、i_limit > out_limit など）"))
    return nothing
end

function pid_gains(fc::FlightComputer, stage::Integer, axis::Integer)
    g = zeros(Float32, 6)
    rc = @ccall $(fc.c.get_pid_gains)(stage::Int32, (axis - 1)::Int32, g::Ptr{Cfloat})::Int32
    rc == 0 || throw(ArgumentError("stage は 0/1、axis は 1..3"))
    return NamedTuple{(:kp, :ki, :kd, :i_limit, :out_limit, :d_lpf_hz)}(Tuple(g))
end

# C は行優先（M1 の roll, pitch, yaw, M2 の …）、Julia は列優先なので、転置して渡す

"""ミキサーの符号表（行 M1..M4 × 列 roll, pitch, yaw、±1）を変える。正しいX字でなければ `ArgumentError`。"""
function set_mixer_sign!(fc::FlightComputer, sign::AbstractMatrix)
    size(sign) == (4, 3) || throw(ArgumentError("符号表は 4×3（M1..M4 × roll, pitch, yaw）"))
    flat = Matrix{Int8}(transpose(sign))
    rc = @ccall $(fc.c.set_mixer_sign)(flat::Ptr{Int8})::Int32
    rc == 0 || throw(ArgumentError("正しいX字の符号表ではありません（各列の和0・列同士が直交）"))
    return nothing
end

function mixer_sign(fc::FlightComputer)
    flat = zeros(Int8, 3, 4)
    @ccall $(fc.c.get_mixer_sign)(flat::Ptr{Int8})::Cvoid
    return permutedims(flat)
end

"""名前つきのパラメータを変える。使える名前は `sim/c/fcsim.c` の `s_ptable`。"""
function set_param!(fc::FlightComputer, name::AbstractString, value::Real)
    rc = @ccall $(fc.c.set_param)(name::Cstring, value::Cfloat)::Int32
    rc == 0 || throw(ArgumentError("$name = $value は設定できません（名前が無いか、範囲外）"))
    return nothing
end

function param(fc::FlightComputer, name::AbstractString)
    value = Ref{Cfloat}()
    rc = @ccall $(fc.c.get_param)(name::Cstring, value::Ref{Cfloat})::Int32
    rc == 0 || throw(KeyError(name))
    return Float64(value[])
end
