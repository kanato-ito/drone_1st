# 4つの飛行の試験を回し、数字を出して、グラフを sim/out/flight_*.png に書く。
#
#   julia --project=sim/scripts sim/scripts/flight.jl            # 4つとも
#   julia --project=sim/scripts sim/scripts/flight.jl hover      # 1つだけ（hover / disturbance / windup / resistance）
using CairoMakie, DroneSim, Statistics
using DroneSim: DEG, Record, at, window

const OUT = joinpath(@__DIR__, "..", "out")
const AXES = ("roll", "pitch", "yaw")

# 日本語の凡例が□にならないよう、入っている日本語フォントを使う（Mac は先頭の2つ）
const JAPANESE_FONTS = ("Hiragino Sans", "Hiragino Kaku Gothic ProN", "Noto Sans CJK JP", "IPAGothic", "Yu Gothic", "Meiryo")
for name in JAPANESE_FONTS
    font = Makie.FreeTypeAbstraction.findfont(name)
    if font !== nothing && font.family_name == name   # findfont は名前が近いだけの別のフォントも返す
        set_theme!(fonts = (; regular = name, bold = name))
        break
    end
end

"""1回の飛行の記録を、時間をそろえた6段のグラフにする（灰色＝アーム中）。"""
function plot_log(log::Vector{Record}, name, title)
    t = [r.t for r in log]
    fig = Figure(size = (1200, 1500))
    Label(fig[0, 1], title * "（灰色＝アーム中）"; fontsize = 18, tellwidth = false)
    row = 0
    panel(ylabel) = Axis(fig[row += 1, 1]; ylabel, xlabel = "時間 [s]", xticklabelsvisible = row == 6, xlabelvisible = row == 6)
    color(i) = Makie.wong_colors()[i]
    draw!(ax, f, i; kw...) = lines!(ax, t, map(f, log); color = color(i), linewidth = 1.2, kw...)

    ax1 = panel("姿勢 [deg]")
    ax2 = panel("角速度 [deg/s]")
    ax3 = panel("指令 [g]")
    for (i, axis) in enumerate(AXES)
        draw!(ax1, r -> r.fc.angle_rad[i] / DEG, i; label = "$axis 推定")
        draw!(ax1, r -> r.fc.target_rad[i] / DEG, i; label = "$axis 目標", linestyle = :dash, alpha = 0.6)
        draw!(ax1, r -> r.truth.angle_rad[i] / DEG, i; label = "$axis 本当", linestyle = :dot)
        draw!(ax2, r -> r.fc.rate_rps[i] / DEG, i; label = "$axis 推定")
        draw!(ax2, r -> r.fc.rate_target_rps[i] / DEG, i; label = "$axis 目標", linestyle = :dash, alpha = 0.6)
        draw!(ax3, r -> r.fc.out_torque_g[i], i; label = "$axis 指令")
        draw!(ax3, r -> r.fc.rate_integ_g[i], i; label = "$axis I項", linestyle = :dot)
    end
    ax4 = panel("デューティ")
    foreach(i -> draw!(ax4, r -> r.fc.duty[i], i; label = "M$i"), 1:4)
    ax5 = panel("電池 [V]")
    draw!(ax5, r -> r.battery_v, 1; label = "端子電圧（モデル）", alpha = 0.6)
    draw!(ax5, r -> r.fc.batt_v, 2; label = "ファームのローパス後")
    ax6 = panel("位置 [m]")
    foreach(i -> draw!(ax6, r -> r.truth.pos_m[i], i; label = ("x", "y", "z（高さ）")[i]), 1:3)

    axes = (ax1, ax2, ax3, ax4, ax5, ax6)
    linkxaxes!(axes...)
    armed = findall(r -> r.fc.armed == 1, log)
    for (i, ax) in enumerate(axes)
        isempty(armed) || translate!(vspan!(ax, t[first(armed)], t[last(armed)]; color = (:gray, 0.12)), 0, 0, -10)
        Legend(fig[i, 2], ax; labelsize = 11, framevisible = false, halign = :left)
        xlims!(ax, 0, t[end])
    end
    mkpath(OUT)
    path = joinpath(OUT, "flight_$name.png")
    save(path, fig)
    println("        グラフ: ", normpath(path))
end

deg(x) = string(round(x / DEG; digits = 2), "°")
max_abs(f, log) = maximum(r -> abs(f(r)), log)

function hover()
    log = DroneSim.hover()
    steady = window(log, 5.0, 8.0)
    armed = log[findfirst(r -> r.fc.armed == 1, log)].t
    lifted = log[findfirst(r -> r.truth.pos_m[3] > 0.01, log)].t
    println("[hover] アーム $(round(armed; digits = 2))s / 浮上 $(round(lifted; digits = 2))s / ",
            "止まった高さ $(round(log[end].truth.pos_m[3]; digits = 3))m")
    println("        5〜8秒の本当の傾き 最大 roll $(deg(max_abs(r -> r.truth.angle_rad[1], steady))) ",
            "pitch $(deg(max_abs(r -> r.truth.angle_rad[2], steady)))")
    plot_log(log, "hover", "1. 離陸してホバリング（0.5m）")
end

function disturbance()
    log = DroneSim.disturbance()
    for (t, axis) in DroneSim.PULSES
        before = log[at(log, t - 0.05)].truth.angle_rad[axis]
        moved(r) = r.truth.angle_rad[axis] - before
        println("[disturbance] $(AXES[axis]): 最大のずれ $(deg(maximum(moved, window(log, t, t + 1.5)))) / ",
                "1〜2秒後のずれ 最大 $(deg(max_abs(moved, window(log, t + 1.0, t + 2.0))))")
    end
    steady = window(log, DroneSim.STEADY_T1 - 1.0, DroneSim.STEADY_T1)
    println("[disturbance] 一定のロールトルク: 最後の1秒の roll 平均 $(deg(mean(r.truth.angle_rad[1] for r in steady)))、",
            "I項 $(round(mean(r.fc.rate_integ_g[1] for r in steady); digits = 3))g")
    plot_log(log, "disturbance", "2. 外乱: ロール・ピッチ・ヨーのパルス（各+1mN·m・30ms）と一定のロールトルク")
end

function windup()
    (; I_ENABLE_OLD_G, I_ENABLE_DECIDED_G, TAU_OLD_S, TAU_DECIDED_S, WINDUP_TAKEOFF) = DroneSim
    for (i_enable, tau) in ((I_ENABLE_OLD_G, TAU_OLD_S), (I_ENABLE_OLD_G, TAU_DECIDED_S), (I_ENABLE_DECIDED_G, TAU_DECIDED_S))
        log = DroneSim.windup(i_enable, tau)
        after = window(log, WINDUP_TAKEOFF, WINDUP_TAKEOFF + 3.0)
        println("[windup] i_enable $(i_enable)g tau_s $(tau)s: 離陸の直前の I項 ",
                "$(round(log[at(log, WINDUP_TAKEOFF - 0.01)].fc.rate_integ_g[1]; digits = 3))g / ",
                "離陸後3秒の roll $(deg(minimum(r.truth.angle_rad[1] for r in after)))〜$(deg(maximum(r.truth.angle_rad[1] for r in after))) / ",
                "推定のずれ 最大 $(deg(max_abs(r -> r.fc.angle_rad[1] - r.truth.angle_rad[1], after)))")
        plot_log(log, "windup_ien$(round(Int, i_enable))g_tau$(tau)s",
                 "3. 傾いた床（ロール+5°）で 8g/モーター待って離陸（i_enable $(i_enable)g、tau_s $(tau)s）")
    end
end

function resistance()
    for ohm in DroneSim.R_SWEEP_OHM
        log = DroneSim.resistance(ohm)
        v = [r.battery_v for r in window(log, 4.0, DroneSim.CLIMB_T)]
        lowest = minimum(r.battery_v for r in window(log, DroneSim.CLIMB_T, 10.0))
        println("[resistance] $(ohm)Ω: ホバリングの端子電圧 $(round(mean(v); digits = 3))V（揺れ ±$(round(std(v); digits = 4))V）/ ",
                "上昇中の最低 $(round(lowest; digits = 3))V / 10秒の高さ $(round(log[end].truth.pos_m[3]; digits = 3))m")
        plot_log(log, "resistance_$(lpad(round(Int, 1000ohm), 3, '0'))mohm", "4. 内部抵抗 $(ohm)Ω でホバリング → 6秒で上昇")
    end
end

const RUNS = Dict("hover" => hover, "disturbance" => disturbance, "windup" => windup, "resistance" => resistance)
for name in (isempty(ARGS) ? ["hover", "disturbance", "windup", "resistance"] : ARGS)
    haskey(RUNS, name) || error("$name は無い。使えるのは: $(join(keys(RUNS), " / "))")
    RUNS[name]()
end
