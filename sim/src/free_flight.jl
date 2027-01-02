# 操縦アプリをつないで、手で飛ばす。実時間で進む。

const VIEW_PERIOD_S = 0.05
const FEED_PERIOD_S = 0.008    # 3Dビューへ送る間隔（画面の 60〜120 枚/秒に足りる）
const MAX_LAG_S = 0.25      # これより遅れたら追いかけるのをやめる（スリープから戻ったときに早送りしない）

"""操縦アプリをつないだまま、1周期進める。"""
function advance_linked!(sim::Simulation, link::GroundLink)
    advance_physics!(sim)
    receive!(link, sim.fc)
    tel = advance_firmware!(sim)
    send!(link, sim.fc)
    return tel
end

"""
    free_flight(; params = DroneParams())

操縦アプリからの操縦で飛ばし、高さと位置をターミナルに出す。3Dビューにも動きを送る。Enter で電源の入れ直し、Ctrl+C で終わる。
"""
function free_flight(; params::DroneParams = DroneParams())
    link = GroundLink()
    feed = UDPSocket()
    Base.exit_on_sigint(false)      # Ctrl+C を InterruptException で受けて、きれいに終わる
    try
        fly_until_interrupted(link, feed, params)
    catch err
        err isa InterruptException || rethrow()
    finally
        close(feed)
        close(link)
    end
end

function fly_until_interrupted(link::GroundLink, feed::UDPSocket, params::DroneParams)
    sim = Simulation(Drone(params))
    reset!(sim)
    restart = Ref(false)
    errormonitor(@async while !eof(stdin)
        readline(stdin)
        restart[] = true
    end)

    tel = telemetry(sim.fc)
    start = time()           # シミュの時刻 0 にあたる実際の時刻
    next_view = next_feed = 0.0
    print("\e[2J")
    while true
        if restart[]
            restart[] = false
            disconnect!(link)            # 実機の電源を切ったときと同じく、設定 TCP は切れる
            reset!(sim)
            tel = telemetry(sim.fc)
            start = time()
        end
        lag = time() - start - time_s(sim)
        lag > MAX_LAG_S && (start += lag)
        while time_s(sim) < time() - start
            tel = advance_linked!(sim, link)
        end
        if time() >= next_feed
            next_feed = time() + FEED_PERIOD_S
            send(feed, ip"127.0.0.1", VIEW_PORT, encode(ViewFrame(time_s(sim), truth(sim.model), tel.state)))
        end
        if time() >= next_view
            next_view = time() + VIEW_PERIOD_S
            draw(stdout, flight_view(truth(sim.model), tel, time_s(sim), hover_thrust_g(params.body), link.app_host !== nothing))
        end
        sleep(0.001)
    end
end
