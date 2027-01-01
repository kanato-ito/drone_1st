# 初代Cの機体モデル（空中＋高さ0で止まるだけの床）。
#
# 状態 VehicleState は書き換えない値で、step(状態, パラメータ, 入力) が次の状態を返す。
# 物理の式は SI 単位（N, N·m, kg, m, s）。推力の実測式だけ g で与えられているので、モーターの中で N に直す。
# 値の出典は各パラメータの横に書いた。「見積もり」は実測で置き換える値、「仮」は値を振って試す値。

# ---------------------------------------------------------------------------
# パラメータ（値はここに集める）
# ---------------------------------------------------------------------------

Base.@kwdef struct MotorParams
    k_thrust_g_per_v::Float64 = 9.4    # 推力[g] ≒ k × デューティ × 電圧[V]（HW設計書7章、M1の実測）
    tau_s::Float64 = 0.070             # 一次遅れの時定数 [s]（実測）
    k_q_m::Float64 = 0.005             # 反トルク = k_q × 推力[N] の係数 [m]。見積もり（0.003〜0.02）→ヨーの試験で実測
    k_i_a_per_g::Float64 = 0.089       # 電流[A] ≒ k × 推力[g]（HW設計書6章の全開3点と7章の70% 23.8g・2.14A）
    spin::Vec4 = Vec4(1, -1, -1, 1)
    # ↑ 反トルクの向き（機体z軸まわりの＋が+1）。時計回りのプロペラは機体を反時計回り（+z）に回す。
    #   ミキサーの符号表のヨーの列と同じ
    thrust_scale::Vec4 = ones(Vec4)
    # ↑ モーターの個体差（1.0 = M1 と同じ）。9.4 は M1 だけの値なので、試験でばらつかせる
end

Base.@kwdef struct BatteryParams
    v_open_v::Float64 = 3.8            # 開放電圧 [V]（満充電 4.35V LiHV〜下限。試験ごとに変える）
    r_internal_ohm::Float64 = 0.0      # 内部抵抗 [Ω]（未測定。電池を買ったら測る。試験では 0〜0.15 を振る）
end

# 基板の外形（kicad/layout/outline_square62_points.md）: モーター穴の中心は Pico の中心から
# 前後・左右に 42.43mm（対角の軸間距離 120mm）。重心は Pico の中心にあるとみなす（電池の位置で変わる）。
const ARM_XY_M = 0.04243

Base.@kwdef struct BodyParams
    mass_kg::Float64 = 0.0595          # 実測（2026-11-27、HW設計書6章）: 電池なし47.5g ＋ 電池12g（Tattu公称、未購入）
    inertia_kgm2::Vec3 = Vec3(5.7e-5, 6.2e-5, 1.16e-4)
    # ↑ Ixx, Iyy, Izz（重心まわり、電池込み）。部品ごとの実測の重さと位置から計算した（2026-11-30）:
    #   基板 15.4g = 外形（62mm角＋アーム＋輪、前の溝・USBの切り欠き・モーターの穴を抜いた約44cm²）に一様
    #   モーター 5.73g×4 = 軸の位置 (±42.43mm, ±42.43mm) の円柱（半径4.25mm・長さ20mm、中心 z+0.2mm）
    #   プロペラ 0.43g×4 = 同じ位置の z+15.8mm（長さ65mmの棒）、輪ゴム 0.3g×4 = 同じ位置
    #   Pico・IMU・部品・はんだ 6.3g = 中央の 51×21mm の板（z+3mm）、電池 12g = 裏面中央の 61×15×7.5mm（長い辺が前後）
    #   重心の高さは約-0.1mm。前後左右の重心のずれ（1〜3mm）による違いは1%ほどなので入れていない。
    #   Iyy が Ixx より大きいのは、電池とPicoの長い辺が前後を向いているため。電池なし（47.5g）なら [5.7e-5, 5.8e-5, 1.12e-4]
    motor_x_m::Vec4 = ARM_XY_M * Vec4(-1, 1, -1, 1)   # 前が＋（M1 右後、M2 右前、M3 左後、M4 左前）
    motor_y_m::Vec4 = ARM_XY_M * Vec4(-1, -1, 1, 1)   # 左が＋
    drag_n_per_mps::Float64 = 0.01     # 並進の空気抵抗 F = −c·v [N/(m/s)]。見積もり（Crazyflie の値の程度）
    angular_drag_nm_per_rps::Float64 = 0.0   # 回転の空気抵抗 τ = −c·ω。既定は無し（効かせて比べる用）
end

Base.@kwdef struct ImuParams
    # 1サンプル（7519Hz）ごとの雑音の標準偏差 = 雑音密度 × √(帯域)。帯域は ODR の半分とした。
    # 角速度: HW設計書7章「30Hz以下の3軸RMS 0.034dps」→ 1軸 0.020dps ÷ √30Hz ≈ 3.6 mdps/√Hz
    #         （データシートの雑音密度と同じくらい）→ × √3760Hz ≈ 0.22dps
    gyro_noise_rps::Float64 = 0.22 * DEG
    # 加速度: 測っていない。データシート程度の 100 µg/√Hz と置いた → × √3760Hz ≈ 6mg
    accel_noise_g::Float64 = 0.006
    gyro_bias_rps::Vec3 = Vec3(0, 0, 0.44 * DEG)
    # ↑ 機体座標。HW設計書7章: 静止でも z軸が +0.44dps ずれていた（x・yは書かれていないので0）
    accel_bias_g::Vec3 = zeros(Vec3)
    # 重心から見たIMUの位置 [m]（機体座標 x前・y左・z上）。発注版基板ではIMUがPicoの左に約22mm
    # （KiCadの配置 A2 X42.5 / Pico中心 X64.5、前が画面の上）。Picoの中心は機体の中心とみなした。
    # 重心は実測（2026-11-30、HW設計書5章「重心の実測」、電池込み59.5g・電池は裏面の中央）で
    # 中心から後ろへ約1.3mm・右へ約2.8mm、高さは基板の厚さの真ん中とほぼ同じ（約-0.1mm）。
    # IMUのチップは基板の厚さの真ん中から約+6mm（モジュールが上面から3mm浮き、厚さ2mm、チップは上面）。
    # → 重心から見て x = +0.0013、y = 0.022 + 0.0028、z = +0.006 を丸めた値。0にすれば重心に置いた形
    pos_body_m::Vec3 = Vec3(0.001, 0.025, 0.006)
end

Base.@kwdef struct DroneParams
    motor::MotorParams = MotorParams()
    battery::BatteryParams = BatteryParams()
    body::BodyParams = BodyParams()
    imu::ImuParams = ImuParams()
end

"""ホバリングに要る、1モーターあたりの推力 [g]。"""
hover_thrust_g(p::BodyParams) = p.mass_kg * 1e3 / 4

"""外から加える力とトルク（外乱）。"""
Base.@kwdef struct Disturbance
    force_world_n::Vec3 = zeros(Vec3)    # 世界座標の力 [N]
    torque_body_nm::Vec3 = zeros(Vec3)   # 機体座標のトルク [N·m]
end

const NO_DISTURBANCE = Disturbance()

# ---------------------------------------------------------------------------
# 姿勢の計算（クォータニオンは (w, x, y, z)、機体 → 世界）
# ---------------------------------------------------------------------------

"""クォータニオンの積 a ⊗ b。"""
function quat_mul(a::Vec4, b::Vec4)
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return Vec4(aw * bw - ax * bx - ay * by - az * bz,
                aw * bx + ax * bw + ay * bz - az * by,
                aw * by - ax * bz + ay * bw + az * bx,
                aw * bz + ax * by - ay * bx + az * bw)
end

"""回転ベクトル（向き = 回転軸、長さ = 角度 [rad]）→ クォータニオン。"""
function quat_from_rotvec(v::Vec3)
    angle = norm(v)
    angle < 1e-12 && return Vec4(1, 0.5v[1], 0.5v[2], 0.5v[3])
    s = sin(0.5angle) / angle
    return Vec4(cos(0.5angle), s * v[1], s * v[2], s * v[3])
end

"""Z-Y-X オイラー角（ファームと同じ定義）→ クォータニオン。"""
function quat_from_euler_zyx(roll, pitch, yaw)
    sr, cr = sincos(0.5roll)
    sp, cp = sincos(0.5pitch)
    sy, cy = sincos(0.5yaw)
    return Vec4(cr * cp * cy + sr * sp * sy,
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy)
end

"""クォータニオン → ロール・ピッチ・ヨー [rad]（Z-Y-X）。"""
function euler_zyx(q::Vec4)
    w, x, y, z = q
    return Vec3(atan(2(w * x + y * z), 1 - 2(x * x + y * y)),
                asin(clamp(2(w * y - z * x), -1.0, 1.0)),
                atan(2(w * z + x * y), 1 - 2(y * y + z * z)))
end

"""機体座標 → 世界座標の回転行列。"""
function rotation(q::Vec4)
    w, x, y, z = q
    return @SMatrix [1-2(y * y + z * z) 2(x * y - w * z) 2(x * z + w * y)
                     2(x * y + w * z) 1-2(x * x + z * z) 2(y * z - w * x)
                     2(x * z - w * y) 2(y * z + w * x) 1-2(x * x + y * y)]
end

"""Z-Y-X オイラー角 → 機体座標から世界座標への回転行列。"""
function euler_zyx_to_matrix(roll, pitch, yaw)
    sr, cr = sincos(roll)
    sp, cp = sincos(pitch)
    sy, cy = sincos(yaw)
    rz = @SMatrix [cy -sy 0.0; sy cy 0.0; 0.0 0.0 1.0]
    ry = @SMatrix [cp 0.0 sp; 0.0 1.0 0.0; -sp 0.0 cp]
    rx = @SMatrix [1.0 0.0 0.0; 0.0 cr -sr; 0.0 sr cr]
    return rz * ry * rx
end

# ---------------------------------------------------------------------------
# 1. モーター（状態は今の推力 [g]）
# ---------------------------------------------------------------------------

"""
推力を `dt` 秒ぶん進める。目指す推力は実測式 T_ss = k × duty × V で、そこへ時定数 τ の一次遅れで近づく。
`dt` の間 T_ss が一定なら、厳密な解は T += (T_ss − T)(1 − e^(−dt/τ))。
"""
function motor_step(p::MotorParams, thrust_g::Vec4, duty::Vec4, v_batt, dt)
    t_ss = p.k_thrust_g_per_v * max(v_batt, 0.0) .* p.thrust_scale .* clamp.(duty, 0.0, 1.0)
    return thrust_g + (t_ss - thrust_g) * (1 - exp(-dt / p.tau_s))
end

"""各モーターの反トルク [N·m]（機体z軸まわり。向きは spin）。同じ推力なら4つの和は0。"""
reaction_torque_nm(p::MotorParams, thrust_g::Vec4) = p.k_q_m * GRAM_TO_N .* p.spin .* thrust_g

"""各モーターの電流 [A]。係数は A/g なので、推力は g のまま掛ける。"""
motor_current_a(p::MotorParams, thrust_g::Vec4) = p.k_i_a_per_g * thrust_g

# ---------------------------------------------------------------------------
# 2. 電池
# ---------------------------------------------------------------------------

"""
端子電圧 = 開放電圧 − 内部抵抗 × 合計電流。

モーターは前の刻みの端子電圧で回す。同じ刻みの中で「電流 → 電圧 → 推力 → 電流」と回すと式が自分自身を
参照するので、1刻み（0.13ms）遅らせて切る。モーターの時定数 70ms に比べて十分短い。
"""
terminal_voltage(p::BatteryParams, current_a) = p.v_open_v - p.r_internal_ohm * current_a

# ---------------------------------------------------------------------------
# 3・4. 剛体（回転・並進・床）
# ---------------------------------------------------------------------------

"""剛体の状態。位置・速度・加速度は世界座標、角速度・角加速度は機体座標。"""
Base.@kwdef struct BodyState
    pos_m::Vec3 = zeros(Vec3)
    vel_mps::Vec3 = zeros(Vec3)
    quat::Vec4 = Vec4(1, 0, 0, 0)          # 水平・北向き
    omega_rps::Vec3 = zeros(Vec3)
    omega_dot_rps2::Vec3 = zeros(Vec3)     # IMU が重心からずれている分の加速度に使う
    accel_mps2::Vec3 = zeros(Vec3)         # IMU の比力に使う
    on_ground::Bool = true
end

"""床に止まっている状態（姿勢はそのまま、動きは0）。"""
resting(pos_m::Vec3, quat::Vec4) = BodyState(; pos_m, quat)

"""
機体座標の力・トルク（モーターから）と外乱で、`dt` 秒ぶん進める。

積分は半陰的オイラー法（先に速度・角速度を進め、その新しい値で位置・姿勢を進める）。刻みが 1/7519 秒と
短いので十分な精度になる（試験でエネルギーと角運動量のずれを確かめる）。

床は世界の z = 0。床の上にいる間は、上向きの力が重さを超えるまで動かない。
傾いたまま着地する・はねる・すべるといった接触は扱わない（MuJoCo版で見る）。
"""
function body_step(p::BodyParams, s::BodyState, force_body_n::Vec3, torque_body_nm::Vec3, dt,
                   disturbance::Disturbance)
    # 並進（世界座標）: m a = R F_body + F_外乱 − c v + m g
    force_world = rotation(s.quat) * force_body_n + disturbance.force_world_n - p.drag_n_per_mps * s.vel_mps
    accel = force_world / p.mass_kg - Vec3(0, 0, G0)

    # 床が支えている（上向きの力が重さを超えていない）
    s.on_ground && accel[3] <= 0 && return resting(s.pos_m, s.quat)

    # 回転（機体座標）: I ω̇ = τ − ω × (I ω)（オイラーの運動方程式）
    inertia = p.inertia_kgm2
    torque = torque_body_nm + disturbance.torque_body_nm - p.angular_drag_nm_per_rps * s.omega_rps
    omega_dot = (torque - cross(s.omega_rps, inertia .* s.omega_rps)) ./ inertia
    omega = s.omega_rps + omega_dot * dt
    # 姿勢: 機体座標の角速度で dt だけ回す。q_new = q ⊗ exp(ω dt / 2)
    quat = normalize(quat_mul(s.quat, quat_from_rotvec(omega * dt)))

    vel = s.vel_mps + accel * dt
    pos = s.pos_m + vel * dt

    # 着地: 高さ0で止める（はねない）
    pos[3] <= 0 && vel[3] <= 0 && return resting(Vec3(pos[1], pos[2], 0), quat)

    return BodyState(pos, vel, quat, omega, omega_dot, accel, false)
end

# ---------------------------------------------------------------------------
# 5. IMU
# ---------------------------------------------------------------------------

"""
IMU が出す (角速度 [rad/s], 比力 [g])、機体座標。

比力 = 加速度 − 重力加速度（を機体座標に直して g 単位に）。静止なら上向きに +1g、自由落下なら 0。
IMU は重心から `pos_body_m` だけずれた所にあり、回ると次の分が加わる（機体座標）:
  a_IMU = a_重心 + ω̇ × r + ω × (ω × r)
"""
function imu_read(p::ImuParams, s::BodyState, rng::AbstractRNG)
    r = p.pos_body_m
    lever = cross(s.omega_dot_rps2, r) + cross(s.omega_rps, cross(s.omega_rps, r))
    accel_g = (rotation(s.quat)' * (s.accel_mps2 + Vec3(0, 0, G0)) + lever) / G0 + p.accel_bias_g
    gyro_rps = s.omega_rps + p.gyro_bias_rps
    if p.gyro_noise_rps > 0
        gyro_rps += p.gyro_noise_rps * randn(rng, Vec3)
    end
    if p.accel_noise_g > 0
        accel_g += p.accel_noise_g * randn(rng, Vec3)
    end
    return gyro_rps, accel_g
end

# ---------------------------------------------------------------------------
# 組み立て
# ---------------------------------------------------------------------------

"""機体まるごとの状態。"""
struct VehicleState
    thrust_g::Vec4        # 各モーターの今の推力
    current_a::Float64    # 合計電流
    v_terminal_v::Float64
    body::BodyState
end

VehicleState(p::DroneParams, body::BodyState = BodyState()) =
    VehicleState(zeros(Vec4), 0.0, p.battery.v_open_v, body)

"""
モーターの推力・反トルクを、機体座標の合計の力 [N] とトルク [N·m] にまとめる。

推力は各モーターの位置で機体の +z 向き。r × (0, 0, F) = (y F, −x F, 0) なので、ロールは左（y>0）、
ピッチは後ろ（x<0）のモーターで正になる（ミキサーの符号表と同じ）。
"""
function motor_wrench(p::DroneParams, thrust_g::Vec4)
    f = thrust_g * GRAM_TO_N
    force = Vec3(0, 0, sum(f))
    torque = Vec3(dot(p.body.motor_y_m, f), -dot(p.body.motor_x_m, f), sum(reaction_torque_nm(p.motor, thrust_g)))
    return force, torque
end

"""デューティ（M1..M4）を `dt` 秒のあいだ加え続けて、機体を1刻み進める。"""
function step(p::DroneParams, s::VehicleState, duty::Vec4, dt, disturbance::Disturbance = NO_DISTURBANCE)
    thrust_g = motor_step(p.motor, s.thrust_g, duty, s.v_terminal_v, dt)   # 前の刻みの端子電圧で回す
    current_a = sum(motor_current_a(p.motor, thrust_g))
    force, torque = motor_wrench(p, thrust_g)
    return VehicleState(thrust_g, current_a, terminal_voltage(p.battery, current_a),
                        body_step(p.body, s.body, force, torque, dt, disturbance))
end

"""記録に残す本当の値（ファームは知らない）。"""
Base.@kwdef struct Truth
    angle_rad::Vec3
    rate_rps::Vec3
    pos_m::Vec3 = zeros(Vec3)
    vel_mps::Vec3 = zeros(Vec3)
    thrust_g::Vec4 = zeros(Vec4)
    current_a::Float64 = 0.0
    on_ground::Bool = false
end

"""
シミュレータ（simulation.jl）が機体モデルに求める形。次の5つを持つ。

- `reset!(model, rng)`            … 初期状態に戻す。ノイズの乱数は `rng` から取る
- `step!(model, duty, dt, dist)`  … 1刻み進める
- `imu!(model)`                   … (角速度 [rad/s], 比力 [g])、機体座標
- `battery_voltage(model)`        … 端子電圧 [V]
- `truth(model)`                  … 記録に残す本当の値（`Truth`）
"""
abstract type DroneModel end

"""初代Cの機体。`initial_euler_rad` は床の上での始めの傾き（ロール, ピッチ, ヨー）。"""
mutable struct Drone <: DroneModel
    const params::DroneParams
    const initial_quat::Vec4
    state::VehicleState
    rng::Xoshiro
end

function Drone(params::DroneParams = DroneParams(); initial_euler_rad = (0.0, 0.0, 0.0))
    quat = quat_from_euler_zyx(initial_euler_rad...)
    return Drone(params, quat, VehicleState(params, BodyState(; quat)), Xoshiro(0))
end

function reset!(d::Drone, rng::Xoshiro)
    d.state = VehicleState(d.params, BodyState(; quat = d.initial_quat))
    d.rng = rng
    return d
end

step!(d::Drone, duty::Vec4, dt, disturbance::Disturbance) = (d.state = step(d.params, d.state, duty, dt, disturbance); d)
imu!(d::Drone) = imu_read(d.params.imu, d.state.body, d.rng)
battery_voltage(d::Drone) = d.state.v_terminal_v

function truth(d::Drone)
    b = d.state.body
    return Truth(euler_zyx(b.quat), b.omega_rps, b.pos_m, b.vel_mps, d.state.thrust_g, d.state.current_a, b.on_ground)
end
