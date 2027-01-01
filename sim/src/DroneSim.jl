"""
実機前の確認用シミュレータ。ファームの本物の C（libfcsim）を、Julia の機体モデルにつないで飛ばす。

- `firmware.jl`  … libfcsim を `@ccall` で呼ぶ
- `vehicle.jl`   … 機体モデル（モーター・電池・剛体・床・IMU）
- `bench.jl`     … 姿勢を外から決めるだけの試験台（物理なし）
- `simulation.jl`… 時間の進め方（物理8刻みごとにファーム1周期）
- `scenarios.jl` … 4つの飛行の試験（hover / disturbance / windup / resistance）
- `ground_link.jl`, `flight_view.jl`, `view_feed.jl`, `free_flight.jl` … 操縦アプリをつないで手で飛ばす

座標と単位の約束（ファームに合わせる）
- 機体座標は x前・y左・z上、世界座標は z上（重力は −z）。IMU基板は x右・y前・z上。
- モーターは M1 右後・時計回り、M2 右前・反時計回り、M3 左後・反時計回り、M4 左前・時計回り（上から見て）。
- 角速度 rad/s、比力 g（重力加速度を1とする）、デューティ 0..1、電圧 V、時間 s。
"""
module DroneSim

using Libdl
using LinearAlgebra
using Printf
using Random
using Sockets
using StaticArrays

const Vec3 = SVector{3,Float64}
const Vec4 = SVector{4,Float64}
const Mat3 = SMatrix{3,3,Float64,9}

const G0 = 9.80665             # 重力加速度 [m/s²]
const GRAM_TO_N = G0 * 1e-3    # 推力 [g] → [N]
const DEG = π / 180

include("firmware.jl")
include("vehicle.jl")
include("bench.jl")
include("simulation.jl")
include("scenarios.jl")
include("ground_link.jl")
include("flight_view.jl")
include("view_feed.jl")
include("free_flight.jl")

end
