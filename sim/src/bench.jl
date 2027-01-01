"""
    BenchModel(attitude = t -> (0.0, 0.0, 0.0); battery_v, gyro_noise_rps, accel_noise_g)

試験台に固定した機体（物理なし）。姿勢は `attitude(t)` が返す（ロール, ピッチ, ヨー）[rad] で外から決め、
デューティでは動かない。「傾けたら推定が追従するか、PID が戻す向きの指令を出すか」の確認に使う。
"""
mutable struct BenchModel{F} <: DroneModel
    const attitude::F
    const battery_v::Float64
    const gyro_noise_rps::Float64
    const accel_noise_g::Float64
    t::Float64
    rot::Mat3
    omega_rps::Vec3
    rng::Xoshiro
end

function BenchModel(attitude = t -> (0.0, 0.0, 0.0); battery_v = 3.8, gyro_noise_rps = 0.0, accel_noise_g = 0.0)
    return BenchModel(attitude, Float64(battery_v), Float64(gyro_noise_rps), Float64(accel_noise_g),
                      0.0, euler_zyx_to_matrix(attitude(0.0)...), zeros(Vec3), Xoshiro(0))
end

function reset!(m::BenchModel, rng::Xoshiro)
    m.t = 0.0
    m.rot = euler_zyx_to_matrix(m.attitude(0.0)...)
    m.omega_rps = zeros(Vec3)
    m.rng = rng
    return m
end

function step!(m::BenchModel, duty::Vec4, dt, disturbance::Disturbance)
    m.t += dt
    rot = euler_zyx_to_matrix(m.attitude(m.t)...)
    # 機体座標の角速度: R_old' R_new ≈ I + [ω]× dt
    rel = m.rot' * rot
    skew = 0.5 * (rel - rel')
    m.omega_rps = Vec3(skew[3, 2], skew[1, 3], skew[2, 1]) / dt
    m.rot = rot
    return m
end

function imu!(m::BenchModel)
    gyro_rps = m.omega_rps + m.gyro_noise_rps * randn(m.rng, Vec3)
    accel_g = m.rot' * Vec3(0, 0, 1) + m.accel_noise_g * randn(m.rng, Vec3)   # 静止: 比力は世界の上向きに 1g
    return gyro_rps, accel_g
end

battery_voltage(m::BenchModel) = m.battery_v
truth(m::BenchModel) = Truth(; angle_rad = Vec3(m.attitude(m.t)), rate_rps = m.omega_rps)
