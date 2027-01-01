# 機体モデル＋ファームで飛ばす試験（src/scenarios.jl の4つ）。
#
# ここで見るのは「いまのファームとゲイン（params.c の仮の値）で、こう振る舞う」という事実。
# ゲインや仕組みを変えて結果が変わったら、それがわかるように数字を書いておく。
using DroneSim: CLIMB_T, HOVER_Z_M, PULSES, PULSE_S, STEADY_NM, STEADY_T1, WINDUP_TAKEOFF, window

max_tilt_deg(log) = maximum(r -> maximum(abs, r.truth.angle_rad[1:2]), log) / DEG
tripped(log) = any(r.fc.tripped == 1 for r in log)

@testset "アーム → 離陸 → ホバリング" begin
    log = DroneSim.hover()
    @test log[first_in(log, FS_FLIGHT)].t < DroneSim.T_TAKEOFF
    @test !tripped(log)
    @test log[end].truth.pos_m[3] ≈ HOVER_Z_M atol = 0.02
    steady = window(log, 5.0, 8.0)
    @test max_tilt_deg(steady) < 1.0
    # 姿勢推定は本当の姿勢に合っている（ロール・ピッチ）
    @test all(maximum(abs, (r.fc.angle_rad - r.truth.angle_rad)[1:2]) < 1.0 * DEG for r in steady)
end

@testset "外乱" begin
    log = DroneSim.disturbance()
    @test !tripped(log)
    angle(t0, t1, axis) = [r.truth.angle_rad[axis] for r in window(log, t0, t1)]

    @testset "パルスを戻す向きに指令が出る（軸 $axis）" for (t, axis) in PULSES
        # パルスは +向き → 直後の指令はその軸で −（戻す向き）。他の軸の指令は小さい
        command = log[at(log, t + PULSE_S)].fc.out_torque_g
        @test command[axis] < 0
        @test maximum(abs, deleteat(command, axis)) < 0.2 * abs(command[axis])
        moved = angle(t - 0.05, t + 1.0, axis)
        @test 0 < maximum(moved .- moved[1]) / DEG < (axis == YAW ? 10.0 : 5.0)
    end

    @testset "ロールとピッチは1秒で収まる（軸 $axis）" for (t, axis) in PULSES[1:2]
        @test maximum(abs, angle(t + 1.0, t + 2.0, axis)) < 0.5 * DEG
    end

    # わかっている問題（2026-11-09）: いまのヨーのゲイン（内側 kp 0.5）では、反トルクの係数 k_q=0.005m（見積もり）の
    # ときヨーが約3.7秒周期でほとんど減らずに揺れ続ける（k_q=0.003 なら広がる）。ヨーは反トルクでしか回せず
    # 効きが弱いので、内側 kp を 2 程度にすると収まる。直ったら @test_broken が知らせるので @test にする
    yaw = PULSES[3]
    before = angle(yaw.t - 0.05, yaw.t, YAW)[1]
    @test_broken maximum(abs, angle(yaw.t + 2.0, yaw.t + 4.0, YAW) .- before) < 1.0 * DEG

    # 一定のトルクを打ち消す差 = τ ÷ (4 × アーム × 1gの力)。内側のI項がそれを持つ
    steady = window(log, STEADY_T1 - 1.0, STEADY_T1)
    need_g = STEADY_NM / (4 * DroneSim.ARM_XY_M * GRAM_TO_N)
    @test mean(r.fc.rate_integ_g[ROLL] for r in steady) ≈ -need_g rtol = 0.2
    @test abs(mean(r.truth.angle_rad[ROLL] for r in steady)) < 1.0 * DEG
end

@testset "傾いた床で待ってから離陸" begin
    (; I_ENABLE_OLD_G, I_ENABLE_DECIDED_G, TAU_OLD_S, TAU_DECIDED_S) = DroneSim
    old = DroneSim.windup(I_ENABLE_OLD_G, TAU_OLD_S)
    old_tau2 = DroneSim.windup(I_ENABLE_OLD_G, TAU_DECIDED_S)
    decided = DroneSim.windup(I_ENABLE_DECIDED_G, TAU_DECIDED_S)
    integ_before(log) = log[at(log, WINDUP_TAKEOFF - 0.01)].fc.rate_integ_g[ROLL]
    after(log) = window(log, WINDUP_TAKEOFF, WINDUP_TAKEOFF + 3.0)
    swing_deg(log) = -minimum(r.truth.angle_rad[ROLL] for r in after(log)) / DEG
    estimate_error(log) = maximum(abs(r.fc.angle_rad[ROLL] - r.truth.angle_rad[ROLL]) for r in after(log)) / DEG

    # しきい値 3g のまま床で 8g 待つと、積分は上限（i_limit 1.0g）に張りつき、
    # 離陸の直後に反対へ大きく傾く。決定を変える理由になった現象
    @test integ_before(old) ≈ -1.0 atol = 1e-3
    @test swing_deg(old) > 5.0
    # 2026-11-13 決定: しきい値 9g なら床の上で積分がたまらず、離陸で傾かない
    @test integ_before(decided) ≈ 0.0 atol = 1e-6
    @test swing_deg(decided) < 1.0
    @test !tripped(old) && !tripped(decided)
    # 傾いたまま横に流れている間、加速度センサーは「水平」に近い値を出し、推定はそれに引かれる。tau_s を延ばすと減る
    @test estimate_error(old) > 5.0
    @test estimate_error(old_tau2) < 0.5 * estimate_error(old)
end

@testset "内部抵抗 $(r_ohm)Ω: 電圧は下がるが揺れない" for r_ohm in (0.0, 0.15)
    log = DroneSim.resistance(r_ohm)   # 低電圧のしきい値は下げてある（V_LOW_FOR_SWEEP）
    steady = window(log, 4.0, CLIMB_T)
    v = [r.battery_v for r in steady]
    @test mean(v) ≈ 3.8 - r_ohm * mean(r.truth.current_a for r in steady) atol = 2e-3
    @test std(v) < 0.01                        # 電圧と推力の補正が揺れ合っていない
    @test log[end].truth.pos_m[3] ≈ 1.0 atol = 0.02
    @test max_tilt_deg(log) < 1.0
end

@testset "既定の v_low 3.6V では、0.05Ω でもホバリング中に降下に入る" begin
    # 設計メモ7章 #7（未決）: 電池が届いて内部抵抗を測ったら、しきい値か判定のしかたを決める
    log = DroneSim.resistance(0.05; v_low = nothing)
    start = log[first_in(log, FS_EMERGENCY_DESCENT)]
    @test start.fc.descent_reason == DroneSim.DESCENT_BATTERY_LOW
    @test start.t < CLIMB_T                    # 上昇の前、ホバリング中に
    @test start.battery_v > 3.5                # 電池そのものはまだ十分ある（開放電圧 3.8V）
    # 自作の床は衝撃を作らないので着地の検出は働かず、降下の上限時間（3秒）で止まる
    @test log[end].fc.state == FS_EMERGENCY_STOP && log[end].truth.pos_m[3] == 0
end
