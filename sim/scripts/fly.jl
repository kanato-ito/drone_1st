# 操縦アプリをつないで、シミュの機体を手で飛ばす。使い方は sim/README.md。
#   julia --project=sim sim/scripts/fly.jl
using DroneSim

DroneSim.free_flight()
