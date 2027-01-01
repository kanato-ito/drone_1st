# つなぎ込み（ファーム ⇄ ポートの偽物 ⇄ simulation.jl）の試験。物理は使わない（BenchModel）。
using DroneSim: BenchModel, Controls, PID_RATE, SAMPLES_PER_CYCLE, Scenario, Simulation, at, ramp01, run!

const ROLL, PITCH, YAW = 1, 2, 3
arm_and_push = t -> Controls(arm = true, thrust_g = 12.5)
hands_off = t -> Controls()

@testset "刻みがファームの実測ODRと同じ" begin
    @test DroneSim.sample_period_s(FC) ≈ 1 / 7519 rtol = 1e-6
end

@testset "静止1秒・水平でアームする" begin
    log = run!(Simulation(BenchModel(), FC), Scenario(2.0, arm_and_push))
    armed = [r.fc.armed == 1 for r in log]
    # 静止が still_hold_ms(1000ms) 続いてから。窓の立ち上がりを含めて 1〜1.6 秒
    @test 1.0 <= log[findfirst(armed)].t <= 1.6
    @test all(iszero(r.fc.duty) for r in log[.!armed])
    @test all(maximum(abs, r.fc.angle_rad[1:2]) < 0.2 * DEG for r in log[armed])
end

@testset "傾いているとアームしない" begin
    model = BenchModel(t -> (20 * DEG, 0.0, 0.0))   # アーム許容10°より傾いている
    log = run!(Simulation(model, FC), Scenario(2.5, arm_and_push))
    @test !any(r.fc.armed == 1 for r in log)
end

@testset "傾けると推定が追従し、戻す向きの指令が出る" begin
    model = BenchModel(t -> (10 * DEG * ramp01(t, 2.0, 2.3), 0.0, 0.0))
    log = run!(Simulation(model, FC), Scenario(3.0, arm_and_push))
    fc = log[at(log, 2.9)].fc
    @test fc.angle_rad[ROLL] ≈ 10 * DEG atol = 0.3 * DEG
    @test fc.out_torque_g[ROLL] < 0   # 目標0°に対して +10° → 戻す向き（負）
    # ミキサーが符号表どおりに配っている: 平均からのずれの向き = 符号表のロール列 × 指令の向き
    @test sign.(fc.motor_g .- mean(fc.motor_g)) == sign.(DroneSim.mixer_sign(FC)[:, ROLL] * fc.out_torque_g[ROLL])
end

@testset "ディスアームで止まる" begin
    log = run!(Simulation(BenchModel(), FC), Scenario(2.5, t -> Controls(arm = t < 2.0, thrust_g = 12.5)))
    @test any(r.fc.armed == 1 for r in log)
    @test all(iszero(r.fc.duty) && r.fc.armed == 0 for r in log if r.t > 2.01)
end

@testset "電池電圧が ADC を通って届く" begin
    log = run!(Simulation(BenchModel(battery_v = 3.62), FC), Scenario(0.5, hands_off))
    @test log[end].fc.batt_raw_v ≈ 3.62 atol = 0.002   # 12bit ADC（分圧比2、基準3.3V）の1カウントは約1.6mV
end

@testset "機体の軸が、IMU基板の軸を往復して戻る" begin
    for (roll, pitch) in ((10.0, 0.0), (0.0, 10.0))
        model = BenchModel(t -> (roll * DEG * ramp01(t, 0.2, 0.5), pitch * DEG * ramp01(t, 0.2, 0.5), 0.0))
        log = run!(Simulation(model, FC), Scenario(1.0, hands_off))
        angle = log[at(log, 0.95)].fc.angle_rad
        @test angle[ROLL] ≈ roll * DEG atol = 0.5 * DEG
        @test angle[PITCH] ≈ pitch * DEG atol = 0.5 * DEG
    end
end

@testset "取り付けを間違えると、別の軸に出る" begin
    model = BenchModel(t -> (10 * DEG * ramp01(t, 0.2, 0.5), 0.0, 0.0))
    log = run!(Simulation(model, FC; imu_mount = Matrix(1.0I, 3, 3)), Scenario(1.0, hands_off))
    angle = log[at(log, 0.95)].fc.angle_rad
    @test abs(angle[ROLL]) < 0.5 * DEG
    @test abs(angle[PITCH]) ≈ 10 * DEG atol = 0.5 * DEG
end

@testset "左手系の取り付けは断る" begin
    @test_throws ArgumentError Simulation(BenchModel(), FC; imu_mount = Diagonal([1.0, 1.0, -1.0]))
end

@testset "ミキサーの符号表が設計メモと同じ" begin
    DroneSim.reset!(FC)
    @test DroneSim.mixer_sign(FC) == [-1 +1 +1    # M1 右後 CW
                                      -1 -1 -1    # M2 右前 CCW
                                      +1 +1 -1    # M3 左後 CCW
                                      +1 -1 +1]   # M4 左前 CW
end

@testset "PWM の遅れの間は前のデューティを保つ" begin
    sim = Simulation(BenchModel(), FC; pwm_delay_samples = 4)
    seen = Vec4[]   # 各刻みで機体に加わるデューティ（外乱の関数は刻みごとに1回呼ばれる）
    watch = t -> (push!(seen, sim.duty); DroneSim.NO_DISTURBANCE)
    run!(sim, Scenario(1.6, arm_and_push; disturbance = watch))
    first_on = findfirst(d -> d[1] > 0, seen)
    # アームした周期（8の倍数の刻み k）から4刻み遅れて、k+5 番目の刻みで初めて効く
    @test (first_on - 5) % SAMPLES_PER_CYCLE == 0
end

@testset "パラメータの検査" begin
    DroneSim.reset!(FC)
    @test_throws ArgumentError DroneSim.set_pid_gains!(FC, PID_RATE, ROLL; kp = 1, ki = 0, kd = 0,
                                                       i_limit = 10, out_limit = 5, d_lpf_hz = 50)
    @test_throws ArgumentError DroneSim.set_mixer_sign!(FC, ones(4, 3))
    @test_throws ArgumentError DroneSim.set_param!(FC, "no.such.param", 1.0)
    @test_throws KeyError DroneSim.param(FC, "no.such.param")
    DroneSim.set_mixer_sign!(FC, -DroneSim.mixer_sign(FC))   # 行と列を取り違えずに往復する
    @test DroneSim.mixer_sign(FC)[1, :] == [1, -1, -1]
    DroneSim.set_param!(FC, "battery.lpf_tau_s", 0.2)
    @test DroneSim.param(FC, "battery.lpf_tau_s") ≈ 0.2 atol = 1e-6
    DroneSim.set_pid_gains!(FC, PID_RATE, ROLL; kp = 1.2, ki = 0.5, kd = 0.01, i_limit = 1, out_limit = 6, d_lpf_hz = 40)
    @test DroneSim.pid_gains(FC, PID_RATE, ROLL).kp ≈ 1.2f0
    DroneSim.reset!(FC)
    @test DroneSim.param(FC, "battery.lpf_tau_s") ≈ 1.0   # reset! で既定値に戻る
end
