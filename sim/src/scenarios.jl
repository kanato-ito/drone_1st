# 機体モデルで飛ばす、最初の4つの試験（設計メモ 6章「シミュレータ」）。
#
#   1. hover        アーム → 離陸 → 高さ0.5mでホバリング
#   2. disturbance  ホバリング中に、ロール・ピッチ・ヨーの順にトルクの短いパルス（外乱）を加え、
#                   戻す向きに指令が出て元の姿勢に戻るかを見る。最後に一定のロールのトルク（重心のずれの代わり）
#   3. windup       傾いた床の上で 8g/モーター（離陸しない推力）のまま待ってから離陸する。積分を始める
#                   しきい値 i_enable_thrust_g と、姿勢推定の時定数 tau_s を比べる
#   4. resistance   電池の内部抵抗を 0〜0.15Ω で振り、ホバリングと上昇で電圧が揺れないかを見る
#
# ファームには高さの制御が無い（目標は姿勢と1モーターあたりの推力）。そこで「操縦者の代わり」の
# AltitudePilot が、機体モデルの本当の高さを見て目標推力を決める（目のよい人が高さを保つのに相当）。

const T_TAKEOFF = 2.5      # アーム（静止1秒＋バイアス）が済んでから上がり始める時刻 [s]
const HOVER_Z_M = 0.5

"""`t0`〜`t1` で 0→1 に滑らかに変わる。"""
function ramp01(t, t0, t1)
    x = clamp((t - t0) / (t1 - t0), 0.0, 1.0)
    return x * x * (3 - 2x)
end

"""
操縦者の代わり。高さの目標 `z_target(t)` [m] に向けて、1モーターあたりの目標推力 [g] を決める。

推力 = ホバリングの推力 + kp × 高さの誤差 − kd × 上下の速さ（PD）。傾いたぶん（1/cos）も足す。
`z_target(t)` が `nothing` の間は `wait_thrust_g`（床で待つ推力）を出す。
"""
Base.@kwdef struct AltitudePilot{F}
    drone::Drone
    z_target::F
    wait_thrust_g::Float64 = 0.0
    kp_g_per_m::Float64 = 8.0
    kd_g_per_mps::Float64 = 6.0
    max_thrust_g::Float64 = 25.0
end

function (pilot::AltitudePilot)(t)
    z = pilot.z_target(t)
    z === nothing && return Controls(arm = true, thrust_g = pilot.wait_thrust_g)
    body = pilot.drone.state.body
    cos_tilt = rotation(body.quat)[3, 3]          # 機体z軸の世界z成分
    thrust = (hover_thrust_g(pilot.drone.params.body) + pilot.kp_g_per_m * (z - body.pos_m[3]) -
              pilot.kd_g_per_mps * body.vel_mps[3]) / max(cos_tilt, 0.5)
    return Controls(arm = true, thrust_g = clamp(thrust, 0.0, pilot.max_thrust_g))
end

"""`t0` から `rise_s` 秒かけて高さ `z` へ上がる目標。"""
takeoff_profile(; z = HOVER_Z_M, t0 = T_TAKEOFF, rise_s = 1.0) =
    t -> t < t0 ? nothing : z * ramp01(t, t0, t0 + rise_s)

fly(drone::Drone, sc::Scenario; seed = 0) = run!(Simulation(drone), sc; seed)

# ---- 1. 離陸 → ホバリング ----

function hover(; params = DroneParams(), duration_s = 8.0, seed = 0)
    drone = Drone(params)
    return fly(drone, Scenario(duration_s, AltitudePilot(; drone, z_target = takeoff_profile())); seed)
end

# ---- 2. 外乱 ----

const PULSE_NM = 1.0e-3     # 30ms で ロール・ピッチは約0.55rad/s、ヨーは約0.3rad/s の角速度になる大きさ
const PULSE_S = 0.030
const PULSES = ((t = 5.0, axis = 1), (t = 7.0, axis = 2), (t = 9.0, axis = 3))   # axis は roll, pitch, yaw
const STEADY_T0, STEADY_T1, STEADY_NM = 11.0, 15.0, 2.0e-4   # ロールに一定のトルク（約0.12g/モーター分）

function disturbance_profile(t)
    torque = zeros(Vec3)
    for pulse in PULSES
        if pulse.t <= t < pulse.t + PULSE_S
            torque = setindex(torque, PULSE_NM, pulse.axis)
        end
    end
    if STEADY_T0 <= t < STEADY_T1
        torque += Vec3(STEADY_NM, 0, 0)
    end
    return Disturbance(torque_body_nm = torque)
end

function disturbance(; params = DroneParams(), seed = 0)
    drone = Drone(params)
    pilot = AltitudePilot(; drone, z_target = takeoff_profile())
    return fly(drone, Scenario(16.0, pilot; disturbance = disturbance_profile); seed)
end

# ---- 3. 床の上での積分ワインドアップ ----

const FLOOR_ROLL_RAD = 5 * DEG      # 床の傾き（アームできる上限 10° の内側）
const WINDUP_TAKEOFF = 6.0

const I_ENABLE_OLD_G = 3.0       # 元の仮の値（浮く推力よりずっと下）
const I_ENABLE_DECIDED_G = 9.0   # 2026-11-13 決定
const TAU_OLD_S = 0.5
const TAU_DECIDED_S = 2.0        # 2026-11-13 決定（初期値。残りは実機で確かめる）

function windup(i_enable_g, tau_s; wait_thrust_g = 8.0, params = DroneParams(), seed = 0)
    drone = Drone(params; initial_euler_rad = (FLOOR_ROLL_RAD, 0.0, 0.0))
    pilot = AltitudePilot(; drone, z_target = takeoff_profile(t0 = WINDUP_TAKEOFF), wait_thrust_g)
    setup!(fc) = begin
        set_param!(fc, "pid.i_enable_thrust_g", i_enable_g)
        set_param!(fc, "attitude.tau_s", tau_s)
    end
    return fly(drone, Scenario(10.0, pilot; setup!); seed)
end

# ---- 4. 電池の内部抵抗 ----

const R_SWEEP_OHM = (0.0, 0.05, 0.10, 0.15)
const CLIMB_T = 6.0
const V_LOW_FOR_SWEEP = 2.9   # 電圧の揺れだけを見るときの低電圧しきい値（ファームの既定 3.6V だと降下に入るため）

"""6秒で 0.5m → 1.0m へ急いで上がる。`v_low = nothing` ならファームの既定の低電圧しきい値のまま。"""
function resistance(r_ohm; v_open_v = 3.8, v_low = V_LOW_FOR_SWEEP, duration_s = 10.0, seed = 0)
    drone = Drone(DroneParams(battery = BatteryParams(; v_open_v, r_internal_ohm = r_ohm)))
    takeoff = takeoff_profile()
    z_target(t) = begin
        z = takeoff(t)
        z === nothing ? nothing : z + 0.5 * ramp01(t, CLIMB_T, CLIMB_T + 0.5)
    end
    setup!(fc) = if v_low !== nothing
        set_param!(fc, "battery.v_min", min(v_low, param(fc, "battery.v_min")))   # params_validate: v_low ≥ v_min
        set_param!(fc, "battery.v_low", v_low)
    end
    return fly(drone, Scenario(duration_s, AltitudePilot(; drone, z_target); setup!); seed)
end

# ---- 記録から区間を取り出す ----

"""時刻 `t` 以降で最初の記録の番号。"""
at(log::Vector{Record}, t) = min(searchsortedfirst(log, t; by = r -> r isa Record ? r.t : r), length(log))

"""`t0` 以上 `t1` 未満の記録。"""
window(log::Vector{Record}, t0, t1) = @view log[at(log, t0):at(log, t1)-1]
