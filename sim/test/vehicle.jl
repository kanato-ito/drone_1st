# 機体モデル（src/vehicle.jl）の物理の試験。ファームは使わない（符号表の試験だけ読む）。
using DroneSim: BatteryParams, BodyParams, BodyState, Disturbance, DroneParams, ImuParams, MotorParams, NO_DISTURBANCE,
    VehicleState, body_step, euler_zyx, euler_zyx_to_matrix, imu_read, motor_current_a, motor_step, motor_wrench,
    quat_from_euler_zyx, reaction_torque_nm, rotation, terminal_voltage

const DT = 1 / 7519
steps(seconds) = round(Int, seconds / DT)

"""`n` 刻みくり返す。"""
repeat_step(f, s, n) = foldl((s, _) -> f(s), 1:n; init = s)

airborne(; kw...) = BodyState(; pos_m = Vec3(0, 0, 10), on_ground = false, kw...)
weight(p) = Vec3(0, 0, p.mass_kg * G0)   # 重さを打ち消す力
quiet_imu(; kw...) = ImuParams(; gyro_noise_rps = 0.0, accel_noise_g = 0.0, gyro_bias_rps = zeros(Vec3), kw...)

@testset "モーター: 一次遅れ" begin
    # デューティ0.36・3.7V → 定常 9.4×0.36×3.7 = 12.52g。τ=70ms で 63%、300ms でほぼ定常
    p = MotorParams()
    t_ss = 9.4 * 0.36 * 3.7
    f(s) = motor_step(p, s, 0.36 * ones(Vec4), 3.7, DT)
    s = repeat_step(f, zeros(Vec4), steps(0.070))
    @test s ≈ fill(t_ss * (1 - exp(-1)), 4) rtol = 1e-3
    s = repeat_step(f, s, steps(0.230))
    @test s ≈ fill(t_ss * (1 - exp(-0.3 / 0.07)), 4) rtol = 1e-3
end

@testset "モーター: 電流と反トルク" begin
    p = MotorParams()
    thrust = 12.5 * ones(Vec4)
    @test all(isapprox.(motor_current_a(p, thrust), 1.11; atol = 0.02))   # HW設計書6章: 12.5g で約1.1A
    # 同じ推力なら反トルクは打ち消し合う。時計回り（M1・M4）は機体を +z（反時計回り）に回す
    torque = reaction_torque_nm(p, thrust)
    @test sum(torque) ≈ 0 atol = 1e-15
    @test sign.(torque) == [1, -1, -1, 1]
    @test torque[1] ≈ 0.005 * 12.5 * GRAM_TO_N
end

@testset "モーター: デューティは 0〜1 に抑える" begin
    p = MotorParams()
    s = repeat_step(s -> motor_step(p, s, Vec4(1.5, -0.2, 0.5, 1.0), 3.7, DT), zeros(Vec4), steps(1.0))
    @test s ≈ [9.4 * 3.7, 0, 9.4 * 0.5 * 3.7, 9.4 * 3.7] rtol = 1e-4
end

@testset "電池: 内部抵抗の電圧降下" begin
    @test terminal_voltage(BatteryParams(v_open_v = 3.8, r_internal_ohm = 0.1), 4.5) ≈ 3.8 - 0.45
    p = DroneParams(battery = BatteryParams(r_internal_ohm = 0.1))
    s = repeat_step(s -> DroneSim.step(p, s, 0.4 * ones(Vec4), DT), VehicleState(p), steps(1.0))
    # 定常: V = V0 − R·4·k_i·k·duty·V → V = V0 / (1 + R·4·k_i·k·duty)
    @test s.v_terminal_v ≈ 3.8 / (1 + 0.1 * 4 * 0.089 * 9.4 * 0.4) rtol = 1e-3
end

@testset "回転: オイラー角の定義がファームと同じ" begin
    for e in ((0.3, -0.2, 1.0), (-0.5, 0.4, -2.5), (0.0, 0.0, 0.0))
        q = quat_from_euler_zyx(e...)
        @test rotation(q) ≈ euler_zyx_to_matrix(e...) atol = 1e-12
        @test euler_zyx(q) ≈ collect(e) atol = 1e-12
    end
end

@testset "回転: 一定のトルクで慣性どおりに回り始める" begin
    p = BodyParams()
    torque = Vec3(1e-4, 0, 0)
    s = repeat_step(s -> body_step(p, s, weight(p), torque, DT, NO_DISTURBANCE), airborne(), steps(0.1))
    alpha = 1e-4 / p.inertia_kgm2[1]
    @test s.omega_rps[1] ≈ alpha * 0.1 rtol = 1e-3
    @test euler_zyx(s.quat)[1] ≈ 0.5 * alpha * 0.1^2 rtol = 1e-2
end

@testset "回転: トルクが無ければエネルギーと角運動量は変わらない" begin
    # ジャイロ効果（ω × Iω）の符号と積分の精度を見る。3軸の慣性が違う物体を斜めに回す
    p = BodyParams(inertia_kgm2 = Vec3(4e-5, 6e-5, 1e-4))
    energy(s) = 0.5 * dot(p.inertia_kgm2 .* s.omega_rps, s.omega_rps)
    momentum(s) = rotation(s.quat) * (p.inertia_kgm2 .* s.omega_rps)   # 世界座標
    s0 = airborne(omega_rps = Vec3(3.0, 0.5, 2.0))
    s1 = repeat_step(s -> body_step(p, s, weight(p), zeros(Vec3), DT, NO_DISTURBANCE), s0, steps(2.0))
    @test energy(s1) ≈ energy(s0) rtol = 2e-3
    @test momentum(s1) ≈ momentum(s0) rtol = 2e-3
    @test norm(s1.quat) ≈ 1 atol = 1e-12
end

@testset "モーターのトルクの向きがファームの符号表と同じ" begin
    DroneSim.reset!(FC)
    p = DroneParams()
    _, t0 = motor_wrench(p, 10 * ones(Vec4))
    for i in 1:4
        _, t1 = motor_wrench(p, setindex(10 * ones(Vec4), 11.0, i))
        @test sign.(t1 - t0) == DroneSim.mixer_sign(FC)[i, :]
    end
end

@testset "並進: 自由落下では比力が 0" begin
    p = BodyParams(drag_n_per_mps = 0.0)
    s = repeat_step(s -> body_step(p, s, zeros(Vec3), zeros(Vec3), DT, NO_DISTURBANCE), airborne(), steps(0.5))
    @test s.pos_m[3] ≈ 10 - 0.5 * G0 * 0.5^2 atol = 2e-3
    _, accel = imu_read(quiet_imu(), s, Xoshiro(0))
    @test norm(accel) < 1e-12
end

@testset "並進: ホバリングの推力で釣り合う" begin
    p = DroneParams()
    force, torque = motor_wrench(p, DroneSim.hover_thrust_g(p.body) * ones(Vec4))
    s = body_step(p.body, airborne(), force, torque, DT, NO_DISTURBANCE)
    @test norm(s.accel_mps2) < 1e-9
    _, accel = imu_read(quiet_imu(), s, Xoshiro(0))
    @test accel ≈ [0, 0, 1] atol = 1e-9
end

@testset "並進: 世界座標の外乱は世界座標の向きに押す" begin
    p = BodyParams(drag_n_per_mps = 0.0)
    push = Disturbance(force_world_n = Vec3(0.01, 0, 0))
    s0 = airborne(quat = quat_from_euler_zyx(0.0, 0.0, π / 2))    # 機首を左（世界の+y）へ
    s = repeat_step(s -> body_step(p, s, weight(p), zeros(Vec3), DT, push), s0, steps(0.1))
    @test s.vel_mps ≈ [0.01 / p.mass_kg * 0.1, 0, 0] rtol = 1e-3
end

@testset "床: 推力が重さを超えるまで動かない" begin
    p = BodyParams()
    s = repeat_step(s -> body_step(p, s, 0.9 * weight(p), Vec3(1e-3, 0, 0), DT, NO_DISTURBANCE), BodyState(), steps(0.5))
    @test s.on_ground && s.pos_m[3] == 0 && iszero(s.omega_rps)
    s = repeat_step(s -> body_step(p, s, 1.1 * weight(p), zeros(Vec3), DT, NO_DISTURBANCE), s, steps(0.5))
    @test !s.on_ground
    @test s.pos_m[3] ≈ 0.5 * 0.1 * G0 * 0.5^2 rtol = 0.05
end

@testset "床: 落ちてきたら高さ0で止まる" begin
    p = BodyParams()
    s0 = BodyState(pos_m = Vec3(1, 2, 0.1), on_ground = false)
    s = repeat_step(s -> body_step(p, s, zeros(Vec3), zeros(Vec3), DT, NO_DISTURBANCE), s0, steps(0.5))
    @test s.on_ground && s.pos_m == [1, 2, 0] && iszero(s.vel_mps)
end

@testset "IMU: 傾いた床の上では重力の向きを機体座標で読む" begin
    s = BodyState(quat = quat_from_euler_zyx(0.1, -0.05, 0.3))
    _, accel = imu_read(quiet_imu(), s, Xoshiro(0))
    @test accel ≈ euler_zyx_to_matrix(0.1, -0.05, 0.3)' * [0, 0, 1] atol = 1e-12
end

@testset "IMU: ノイズとバイアス" begin
    p = ImuParams()
    rng = Xoshiro(1)
    n = 20_000
    samples = [imu_read(p, BodyState(), rng) for _ in 1:n]
    for axis in 1:3
        gyro = [s[1][axis] for s in samples]
        accel = [s[2][axis] for s in samples]
        @test mean(gyro) ≈ p.gyro_bias_rps[axis] atol = 4 * p.gyro_noise_rps / sqrt(n)
        @test std(gyro) ≈ p.gyro_noise_rps rtol = 0.03
        @test mean(accel) ≈ (axis == 3) atol = 1e-3
        @test std(accel) ≈ p.accel_noise_g rtol = 0.03
    end
end

@testset "IMU: 重心からのずれで、回転の加速度が乗る" begin
    p = BodyParams(drag_n_per_mps = 0.0)
    r = Vec3(0, 0.022, 0)
    lever_part(s) = imu_read(quiet_imu(pos_body_m = r), s, Xoshiro(0))[2] -
                    imu_read(quiet_imu(pos_body_m = zeros(Vec3)), s, Xoshiro(0))[2]
    # ヨーで一定の速さ 5 rad/s に回す: 左にずれたIMUは右向き（-y）に ω²r の加速度を受ける
    s = body_step(p, airborne(omega_rps = Vec3(0, 0, 5)), zeros(Vec3), zeros(Vec3), DT, NO_DISTURBANCE)
    @test lever_part(s) ≈ [0, -25 * 0.022 / G0, 0] atol = 1e-6
    # 止まった状態からロールのトルクだけ: 角加速度 α で z に α×r（ロール α>0 で左が上がる → +z）
    s = body_step(p, airborne(), zeros(Vec3), Vec3(1e-3, 0, 0), DT, NO_DISTURBANCE)
    alpha = 1e-3 / p.inertia_kgm2[1]
    w = s.omega_rps
    @test lever_part(s) ≈ (cross(Vec3(alpha, 0, 0), r) + cross(w, cross(w, r))) / G0 atol = 1e-9
    @test lever_part(s)[3] ≈ alpha * 0.022 / G0 rtol = 1e-3
end
