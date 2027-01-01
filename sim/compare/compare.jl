# Python版（dump_python.py の CSV）と Julia版を、ノイズなしで突き合わせる。
#   julia --project=sim sim/compare/compare.jl
using DroneSim, DroneSim.StaticArrays
using DroneSim: DEG, DroneParams, ImuParams

const OUT = joinpath(@__DIR__, "..", "out")
quiet = DroneParams(imu = ImuParams(gyro_noise_rps = 0.0, accel_noise_g = 0.0))

runs = [
    "hover" => () -> DroneSim.hover(params = quiet),
    "disturbance" => () -> DroneSim.disturbance(params = quiet),
    "windup_old" => () -> DroneSim.windup(DroneSim.I_ENABLE_OLD_G, DroneSim.TAU_OLD_S; params = quiet),
    "windup_decided" => () -> DroneSim.windup(DroneSim.I_ENABLE_DECIDED_G, DroneSim.TAU_DECIDED_S; params = quiet),
]

for (name, run) in runs
    python = [parse.(Float64, split(line, ',')) for line in eachline(joinpath(OUT, "compare_$name.csv"))]
    julia = run()
    length(python) == length(julia) || error("$name: 周期の数が違います（$(length(python)) と $(length(julia))）")
    pairs = collect(zip(python, julia))
    state = count(((p, j),) -> p[2] != j.fc.state, pairs)
    angle = maximum(((p, j),) -> maximum(abs, p[3:5] - j.truth.angle_rad), pairs) / DEG
    pos = maximum(((p, j),) -> maximum(abs, p[6:8] - j.truth.pos_m), pairs) * 1e3
    duty = maximum(((p, j),) -> maximum(abs, p[9:12] - j.fc.duty), pairs)
    println("$name: $(length(julia))周期  状態の違い $state 周期  差の最大: 姿勢 $(round(angle; sigdigits = 2))°  ",
            "位置 $(round(pos; sigdigits = 2))mm  デューティ $(round(duty; sigdigits = 2))")
end
