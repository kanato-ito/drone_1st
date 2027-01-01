# 操縦アプリ（ground_station/）とつなぐソケット。実機の Wi-Fi の代わりに、この Mac の中（127.0.0.1）で待つ。
#
#   操縦アプリ ── UDP 47001（操縦・見ているだけ）──▶ シミュ
#   操縦アプリ ◀── UDP 47002（ログ）────────────── シミュ
#   操縦アプリ ◀─▶ TCP 47003（パラメータ。同時に1つだけ）── シミュ
#
# バイト列の中身は libfcsim に入ったファームの本物のコードが読み書きする（firmware.jl の udp_receive! など）。
# 受信は裏のタスクが受け皿にためるだけで、ファームに触るのは service! を呼ぶ側だけ。

const CONTROL_PORT, LOG_PORT, CONFIG_PORT = 47001, 47002, 47003
const LOG_PACKET_MAX = 828

"""
    GroundLink(; control_port, log_port, config_port)

操縦アプリを待つ口。使い終わったら `close`。ポートを変えられるのは試験のため。
"""
mutable struct GroundLink
    const udp::UDPSocket
    const listener::Sockets.TCPServer
    const log_port::Int
    const packets::Channel{Tuple{IPAddr,Vector{UInt8}}}   # 受けた UDP パケット（送り元, 中身）
    app_host::Union{Nothing,IPAddr}                       # ログの送り先（最後に有効なパケットを送ってきた相手）
    client::Union{Nothing,TCPSocket}                      # 設定 TCP の相手
    config_bytes::Vector{UInt8}                           # 設定 TCP で受けて、まだファームに渡していない分
    const buffer::Vector{UInt8}
end

function GroundLink(; control_port = CONTROL_PORT, log_port = LOG_PORT, config_port = CONFIG_PORT)
    udp = UDPSocket()
    bind(udp, ip"127.0.0.1", control_port) ||
        error("UDP $control_port 番が使われています。にせの機体（FakeDrone）や別のシミュが動いていれば止めてください")
    listener = try
        listen(ip"127.0.0.1", config_port)
    catch
        close(udp)
        error("TCP $config_port 番が使われています。にせの機体（FakeDrone）や別のシミュが動いていれば止めてください")
    end
    link = GroundLink(udp, listener, log_port, Channel{Tuple{IPAddr,Vector{UInt8}}}(256), nothing, nothing,
                      UInt8[], zeros(UInt8, LOG_PACKET_MAX))
    errormonitor(@async receive_packets(link))
    errormonitor(@async accept_clients(link))
    return link
end

"""ソケットを閉じたことで起きたエラーなら無視し、そうでなければ投げ直す。"""
ignore_if_closed(err, socket) = isopen(socket) ? rethrow(err) : nothing

function receive_packets(link::GroundLink)
    try
        while true
            from, data = recvfrom(link.udp)
            # 取り出しが追いつかないときは捨てる（UDP と同じ。古い操縦をためて後から効かせない）
            Base.n_avail(link.packets) < link.packets.sz_max && put!(link.packets, (from.host, data))
        end
    catch err
        ignore_if_closed(err, link.udp)
    end
end

function accept_clients(link::GroundLink)
    try
        while true
            client = accept(link.listener)
            if link.client === nothing
                link.client = client
                empty!(link.config_bytes)
                errormonitor(@async receive_config(link, client))
            else
                close(client)   # 同時に1つだけ（機体と同じ）
            end
        end
    catch err
        ignore_if_closed(err, link.listener)
    end
end

function receive_config(link::GroundLink, client::TCPSocket)
    try
        while !eof(client)
            append!(link.config_bytes, readavailable(client))
        end
    catch err
        err isa Base.IOError || rethrow()   # 相手が突然切れた
    finally
        disconnect!(link, client)
    end
end

"""設定 TCP の接続を片付ける。"""
function disconnect!(link::GroundLink, client::TCPSocket)
    close(client)
    if link.client === client
        link.client = nothing
        empty!(link.config_bytes)
    end
end

disconnect!(link::GroundLink) = link.client === nothing ? nothing : disconnect!(link, link.client)

"""たまっている操縦とパラメータの要求をファームに渡す。ファームの周期の前に呼ぶ。"""
function receive!(link::GroundLink, fc::FlightComputer)
    while isready(link.packets)
        host, data = take!(link.packets)
        udp_receive!(fc, data) != 0 && (link.app_host = host)
    end
    client = link.client
    client === nothing && return
    while (used = tcp_receive!(fc, link.config_bytes)) > 0
        deleteat!(link.config_bytes, 1:used)
    end
    used < 0 && disconnect!(link, client)   # 不正なフレームは接続を閉じる（機体と同じ）
    return
end

"""ファームのログと返信を操縦アプリへ送る。ファームの周期の後に呼ぶ。"""
function send!(link::GroundLink, fc::FlightComputer)
    while (len = udp_log!(fc, link.buffer)) > 0
        link.app_host === nothing || send(link.udp, link.app_host, link.log_port, link.buffer[1:len])
    end
    while (len = tcp_reply!(fc, link.buffer)) > 0
        client = link.client
        client === nothing && continue       # 相手がいなければ、返信は捨てる（機体と同じ）
        try
            write(client, link.buffer[1:len])
        catch err
            err isa Base.IOError || rethrow()
            disconnect!(link, client)
        end
    end
end

function Base.close(link::GroundLink)
    disconnect!(link)
    close(link.listener)
    close(link.udp)
end
