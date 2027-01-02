# 操縦アプリとの通信。アプリの代わりに本物のソケットで 32B の操縦などを送り、返ってくるものを見る。
# 形式は docs/step4_comm.md。ファームの変換コードと別に、ここで組み立てて突き合わせる。
using Sockets
using DroneSim: FLAG_DISARM, GroundLink, advance_linked!

function crc32(bytes)
    crc = 0xffffffff
    for b in bytes
        crc ⊻= b
        for _ in 1:8
            crc = isodd(crc) ? (crc >> 1) ⊻ 0xedb88320 : crc >> 1
        end
    end
    return ~crc
end

"""値を、すき間なしのリトルエンディアンで並べる。"""
pack(values...) = reduce(vcat, [collect(reinterpret(UInt8, [htol(v)])) for v in values])
unpack(T, bytes, offset) = ltoh(only(reinterpret(T, bytes[offset+1:offset+sizeof(T)])))   # offset は仕様書どおり 0 から

with_crc(body) = vcat(body, pack(crc32(body)))
control_packet(seq; throttle = 0.0, flags = 0) =
    with_crc(vcat(b"D1", UInt8[1, 1], pack(UInt32(seq), 0.0f0, 0.0f0, 0.0f0, Float32(throttle), UInt32(flags))))
watch_packet(seq) = with_crc(vcat(b"D1", UInt8[1, 3], pack(UInt32(seq))))
get_param_frame(id, request) = vcat(pack(UInt16(8)), UInt8[5, 0], pack(UInt16(id), UInt32(request)))
set_param_frame(id, request, value) = vcat(pack(UInt16(12)), UInt8[1, 0], pack(UInt16(id), UInt32(request), Float32(value)))

"""アプリの代わり。届いたログをためる。"""
struct FakeApp
    socket::UDPSocket
    logs::Vector{Vector{UInt8}}
    drone_port::Int
    seq::Base.RefValue{Int}
end

function FakeApp(log_port, drone_port)
    socket = UDPSocket()
    bind(socket, ip"127.0.0.1", log_port)
    app = FakeApp(socket, [], drone_port, Ref(0))
    @async try
        while true
            push!(app.logs, recv(socket))
        end
    catch
        isopen(socket) && rethrow()
    end
    return app
end

send_bytes(app, bytes) = send(app.socket, ip"127.0.0.1", app.drone_port, bytes)

# 試験用のポート（本番の 47001〜47003 を避け、動いているシミュやアプリとぶつからないようにする）
const TEST_PORTS = (control_port = 48001, log_port = 48002, config_port = 48003)

function with_link(f; model = DroneSim.Drone())
    sim = Simulation(model, FC)
    DroneSim.reset!(sim)
    link = GroundLink(; TEST_PORTS...)
    app = FakeApp(TEST_PORTS.log_port, TEST_PORTS.control_port)
    try
        f(sim, link, app)
    finally
        close(app.socket)
        close(link)
    end
end

"""`seconds` 秒ぶん進める。50Hz で `packet(seq)` を送る（`nothing` なら何も送らない）。"""
function advance!(sim, link, app, seconds, packet = nothing)
    tel = DroneSim.telemetry(sim.fc)
    for i in 1:round(Int, seconds / (SAMPLES_PER_CYCLE * sim.dt))
        if packet !== nothing && i % 19 == 1
            send_bytes(app, packet(app.seq[] += 1))
            sleep(0.0005)     # 受信のタスクに順番を渡す
        end
        tel = advance_linked!(sim, link)
    end
    sleep(0.01)
    return tel
end

@testset "操縦 → ファーム、ログ → アプリ" begin
    with_link() do sim, link, app
        @test advance!(sim, link, app, 0.1).state == FS_WAIT_COMM
        @test isempty(app.logs)                       # 誰からも来ていなければ送らない
        # 「見ているだけ」はログの送り先になるだけで、通信が来たとは数えない
        @test advance!(sim, link, app, 0.1, watch_packet).state == FS_WAIT_COMM
        @test !isempty(app.logs)
        @test advance!(sim, link, app, 1.5, control_packet).state == FS_STANDBY
        tel = advance!(sim, link, app, 0.1, seq -> control_packet(seq; flags = FLAG_ARM_REQ))
        @test tel.state == FS_FLIGHT
        tel = advance!(sim, link, app, 0.5, seq -> control_packet(seq; throttle = 0.6))
        @test tel.target_thrust_g ≈ 0.6 * 28 rtol = 1e-3
        @test truth(sim.model).pos_m[3] > 0           # 浮いた（浮くのは約53%）

        log = app.logs[end]
        @test length(log) == 828 && log[1:4] == [0x44, 0x31, 0x01, 0x02] && log[5] == 8
        @test unpack(UInt32, log, 824) == crc32(log[1:824])
        record = log[8+7*102+1:8+8*102]               # 8件目（最新）
        @test record[24] == FS_FLIGHT
        @test unpack(UInt16, record, 18) ≈ 3800 atol = 3                       # 電池 [mV]
        @test unpack(Float32, record, 66) ≈ tel.target_thrust_g
        first_seqs = [unpack(UInt32, l, 8) for l in app.logs]
        @test all(==(8), diff(Int.(first_seqs)))      # 抜けも重なりもない

        # ディスアームと、こわれたパケット
        @test advance!(sim, link, app, 0.05, seq -> control_packet(seq; flags = FLAG_DISARM)).state == FS_STANDBY
        broken = control_packet(10_000; flags = FLAG_ESTOP)
        broken[10] ⊻= 0x01
        send_bytes(app, broken)
        @test advance!(sim, link, app, 0.05, control_packet).state == FS_STANDBY
        @test advance!(sim, link, app, 0.05, seq -> control_packet(seq; flags = FLAG_ESTOP)).state == FS_EMERGENCY_STOP
    end
end

@testset "アプリが黙ると、飛行中なら非常時降下" begin
    with_link() do sim, link, app
        advance!(sim, link, app, 1.5, control_packet)
        advance!(sim, link, app, 0.1, seq -> control_packet(seq; flags = FLAG_ARM_REQ))
        advance!(sim, link, app, 0.5, seq -> control_packet(seq; throttle = 0.55))
        @test advance!(sim, link, app, 0.3).state == FS_FLIGHT
        tel = advance!(sim, link, app, 0.3)
        @test tel.state == FS_EMERGENCY_DESCENT && tel.descent_reason == DroneSim.DESCENT_COMM_LOST
    end
end

@testset "パラメータの読み書き（設定 TCP）" begin
    with_link() do sim, link, app
        client = connect(ip"127.0.0.1", TEST_PORTS.config_port)
        function request(frame)
            write(client, frame)
            sleep(0.01)
            advance!(sim, link, app, 0.02, control_packet)
            reply = read(client, 14)
            @test reply[1:3] == [0x0c, 0x00, 0x80]
            return (result = reply[4], id = unpack(UInt16, reply, 4), request = unpack(UInt32, reply, 6), value = unpack(Float32, reply, 10))
        end
        advance!(sim, link, app, 0.1, control_packet)
        @test request(get_param_frame(102, 7)) == (result = 0x00, id = 102, request = 7, value = 500.0f0)
        @test request(set_param_frame(102, 8, 800)).result == 0x00
        @test DroneSim.param(FC, "safety.comm_timeout_ms") == 800
        refused = request(set_param_frame(102, 9, 0))      # 範囲外: 断り、値はそのまま
        @test refused.result == 0x02 && refused.value == 800

        second = connect(ip"127.0.0.1", TEST_PORTS.config_port)
        @test eof(second)                                  # 2つ目の接続は断る
        write(client, UInt8[0x00, 0x00])                   # 長さ 0 のフレームは不正 → 閉じる
        sleep(0.01)
        advance!(sim, link, app, 0.02)
        @test eof(client) && link.client === nothing
        third = connect(ip"127.0.0.1", TEST_PORTS.config_port)   # つなぎ直せる
        sleep(0.01)
        @test link.client !== nothing
        close(third)
    end
end

@testset "高さと位置の表示" begin
    gauge = DroneSim.altitude_gauge(0.5)
    @test findfirst(contains('●'), gauge) == DroneSim.MAP_ROWS - 5
    @test contains(DroneSim.altitude_gauge(9.9)[1], '▲')
    @test contains(DroneSim.altitude_gauge(0.0)[end], '●')
    # 前へ1m・右へ1m: 真ん中（11行, 21列）から上へ5行、右へ10列。左を向いていれば ←
    map = DroneSim.floor_map(Vec3(1, -1, 0), π / 2)
    @test collect(map[6])[31] == '←'
    @test all(length(line) == DroneSim.MAP_COLUMNS for line in map)
    @test collect(DroneSim.floor_map(Vec3(99, 99, 0), 0.0)[1])[1] == '↑'   # 遠くなら端に出す
end

@testset "3Dビューへ送る1コマ" begin
    angle = Vec3(0.3, -0.2, 2.5)
    sent = DroneSim.ViewFrame(1.5, DroneSim.Truth(; angle_rad = angle, rate_rps = zeros(Vec3), pos_m = Vec3(1, 2, 3),
                                                  thrust_g = Vec4(1, 2, 3, 4)), FS_FLIGHT)
    bytes = DroneSim.encode(sent)
    got = DroneSim.decode_view_frame(bytes)
    @test got === sent && got.state == FS_FLIGHT
    @test DroneSim.euler_zyx(got.quat) ≈ angle
    @test DroneSim.decode_view_frame(bytes[1:end-1]) === nothing
end
