# 先に libfcsim をビルドしておくこと:  cmake -S sim -B sim/build && cmake --build sim/build
#   julia --project=sim -e 'using Pkg; Pkg.test()'
using DroneSim
using DroneSim: DEG, G0, GRAM_TO_N, Vec3, Vec4
using DroneSim.StaticArrays, LinearAlgebra, Random, Statistics, Test

const FC = DroneSim.FlightComputer()   # ファームは1プロセスに1台なので、試験全体で使い回す

@testset "DroneSim" begin
    @testset "機体モデル" include("vehicle.jl")
    @testset "つなぎ込み" include("glue.jl")
    @testset "状態機械と安全" include("states.jl")
    @testset "飛行" include("flight.jl")
    @testset "操縦アプリとの通信" include("link.jl")
end
