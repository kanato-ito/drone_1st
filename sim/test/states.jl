# 本物の control_loop の状態機械と安全の仕組みを、シミュの上で確かめる。
# 前半はファームを直接1周期ずつ回す小さな試験、後半は機体モデルで飛ばしながらの試験。
using DroneSim: AltitudePilot, Drone, FLAG_ARM_REQ, FLAG_ESTOP, FS_EMERGENCY_DESCENT, FS_EMERGENCY_STOP, FS_FLIGHT,
    FS_STANDBY, FS_WAIT_COMM, takeoff_profile, truth

"""水平に静止した IMU のサンプルを積みながら、ファームを1周期ずつ回す。"""
mutable struct Bench
    t_us::Int
    again::Bool          # 直近の周期が「すぐもう一度回す」を返したか
    Bench() = (DroneSim.reset!(FC); new(0, false))
end

function cycle!(b::Bench; n_samples = SAMPLES_PER_CYCLE, int1 = true, packet = nothing)
    for _ in 1:n_samples
        DroneSim.push_imu!(FC, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0))   # 基板の軸でも z は上
    end
    b.t_us += 1064
    DroneSim.set_time_us!(FC, b.t_us)
    packet === nothing || DroneSim.send_packet!(FC; packet...)
    b.again = DroneSim.run_cycle!(FC, int1)
    return DroneSim.telemetry(FC)
end

cycles!(b::Bench, n; kw...) = last([cycle!(b; kw...) for _ in 1:n])

# パケットが届くと通信待機 → 飛行指示待機。静止1秒でバイアスが求まる
standby!(b::Bench) = cycles!(b, 1500; packet = (throttle = 0.0,))

function arm!(b::Bench; throttle = 0.0)
    cycle!(b; packet = (; throttle))
    return cycles!(b, 5; packet = (; throttle, flags = FLAG_ARM_REQ))
end

function flying()
    b = Bench()
    standby!(b)
    arm!(b)
    tel = cycles!(b, 20; packet = (throttle = 0.45,))
    @test tel.state == FS_FLIGHT && all(>(0), DroneSim.duty(FC))
    return b
end

stopped_by(tel, reason) = tel.state == FS_EMERGENCY_STOP && tel.estop_reason == reason && iszero(DroneSim.duty(FC))

@testset "1周期でたまったサンプルを全部読む" begin
    b = Bench()
    tel = cycle!(b)
    @test tel.batch_count == SAMPLES_PER_CYCLE && DroneSim.imu_pending(FC) == 0 && !b.again
    tel = cycle!(b; n_samples = 0)             # INT1は来たのにサンプル0個
    @test tel.batch_count == 0 && tel.no_sample_count == 1
    @test DroneSim.wdt_feed_count(FC) == 2     # どの周期でも餌をやる
    @test DroneSim.wdt_timeout_ms(FC) == 100   # 初期化の最後にWDTを開始（params の既定）
end

@testset "パケットが来ると通信待機から飛行指示待機へ" begin
    b = Bench()
    @test cycles!(b, 10).state == FS_WAIT_COMM
    @test cycle!(b; packet = (throttle = 0.0,)).state == FS_STANDBY
end

@testset "アームには 0→1 の変化・スロットル0・バイアスが要る" begin
    b = Bench()
    # 待機に着く前から押しっぱなしのボタンではアームしない
    tel = cycles!(b, 1500; packet = (throttle = 0.0, flags = FLAG_ARM_REQ))
    @test tel.state == FS_STANDBY && tel.bias_ready == 1
    @test arm!(b; throttle = 0.2).state == FS_STANDBY   # スロットルが 0 でない（arm_throttle_tol 0.05）
    @test arm!(b).state == FS_FLIGHT

    b = Bench()
    cycles!(b, 200; packet = (throttle = 0.0,))         # 静止 0.2 秒: バイアスはまだ
    tel = arm!(b)
    @test tel.bias_ready == 0 && tel.state == FS_STANDBY
end

@testset "非常停止の旗はラッチする" begin
    b = flying()
    @test stopped_by(cycles!(b, 3; packet = (throttle = 0.4, flags = FLAG_ESTOP)), DroneSim.ESTOP_OPERATOR)
    # 旗を下ろしても抜けない（電源の入れ直しだけ）
    @test cycles!(b, 50; packet = (throttle = 0.0,)).state == FS_EMERGENCY_STOP
end

@testset "サンプル0個: 前回の指令を保ち、16周期でIMU途絶" begin
    b = flying()
    before = DroneSim.duty(FC)
    @test cycles!(b, 15; n_samples = 0).state == FS_FLIGHT
    @test DroneSim.duty(FC) ≈ before
    @test stopped_by(cycle!(b; n_samples = 0), DroneSim.ESTOP_IMU_TIMEOUT)
end

@testset "INT1が来ない・読み出し3回連続失敗でIMU途絶" begin
    @test stopped_by(cycle!(flying(); int1 = false), DroneSim.ESTOP_IMU_TIMEOUT)

    b = flying()
    DroneSim.fail_imu_reads!(FC, 2)
    @test cycles!(b, 2).state == FS_FLIGHT    # 2回までは続ける
    cycle!(b)                                 # 1回読めれば、数え直し
    DroneSim.fail_imu_reads!(FC, 3)
    @test stopped_by(cycles!(b, 3), DroneSim.ESTOP_IMU_TIMEOUT)
end

@testset "INT1の張り付きは8回でラッチしてIMU途絶" begin
    b = flying()
    DroneSim.set_int1_pin_high!(FC, true)
    tel = cycle!(b)          # 読み終えてもピンが High →「すぐもう一度」
    @test b.again
    n = 1
    while b.again && n < 20
        tel = cycle!(b; n_samples = 0)
        n += 1
    end
    @test tel.int1_stuck == 1 && !b.again     # ラッチしたら、もう読み直さない
    @test stopped_by(tel, DroneSim.ESTOP_IMU_TIMEOUT)
    DroneSim.set_int1_pin_high!(FC, false)
end

# ---- 機体モデルで飛ばしながら ----

first_in(log, state) = findfirst(r -> r.fc.state == state, log)
hovering(drone) = AltitudePilot(; drone, z_target = takeoff_profile())

@testset "飛行中の通信途絶で非常時降下し、止まる" begin
    drone = Drone()
    log = run!(Simulation(drone, FC), Scenario(9.0, hovering(drone); link_up = t -> t < 5.0))
    i = first_in(log, FS_EMERGENCY_DESCENT)
    @test log[i].fc.descent_reason == DroneSim.DESCENT_COMM_LOST
    @test 5.4 < log[i].t < 5.7                # comm_timeout_ms（500ms）たってから
    @test all(maximum(abs, r.truth.angle_rad[1:2]) < 2 * DEG for r in log[i:end])   # 降下中も姿勢は保つ
    @test log[end].truth.pos_m[3] == 0 && log[end].fc.state == FS_EMERGENCY_STOP
end

@testset "傾き60°で非常停止" begin
    model = BenchModel(t -> (70 * DEG * ramp01(t, 2.5, 3.5), 0.0, 0.0))
    log = run!(Simulation(model, FC), Scenario(4.0, arm_and_push))
    @test first_in(log, FS_FLIGHT) !== nothing
    i = first_in(log, FS_EMERGENCY_STOP)
    @test log[i].fc.estop_reason == DroneSim.ESTOP_TILT_EXCEEDED
    @test log[i].fc.angle_rad[1] ≈ 60 * DEG atol = 3 * DEG
    @test all(iszero(r.fc.duty) for r in log[i:end])
end

@testset "飛行中のディスアームで待機に戻る" begin
    drone = Drone()
    pilot = hovering(drone)
    log = run!(Simulation(drone, FC), Scenario(5.5, t -> t > 5.0 ? Controls() : pilot(t)))
    @test log[at(log, 4.9)].fc.state == FS_FLIGHT
    @test log[end].fc.state == FS_STANDBY && iszero(log[end].fc.duty)
end
