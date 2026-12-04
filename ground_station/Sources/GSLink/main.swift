// 通信係（GSLink）：画面とは別のプロセスで動き、コントローラーを読んで 50Hz で機体へ操縦を送り、
// 機体からのログを受け取って画面に知らせる。画面が固まったり落ちたりしても、ここは止まらない（設計メモ2章）。
import AppKit
import Foundation
import GameController
import GSShared

setvbuf(stdout, nil, _IOLBF, 0)

// このポートを取れたら自分が唯一の通信係。取れなければ、別の通信係がもう動いている。
let requestSocket: UDPSocket
do {
    requestSocket = try UDPSocket(bindPort: LinkPorts.helperCommand)
} catch {
    print("[GSLink] 通信係はすでに動いているので終了します（\(error)）")
    exit(0)
}
let statusSocket: UDPSocket
let droneSocket: UDPSocket
do {
    statusSocket = try UDPSocket(bindPort: nil)
    // 機体からのログは Wi-Fi から来るので、すべてのネットワークで受ける。
    // 操縦もこのソケットから送る（機体はログを「送ってきた相手の IP:47002」へ返す）
    droneSocket = try UDPSocket(bindPort: Wire.logPort, anyAddress: true)
} catch {
    print("[GSLink] ソケットを作れません（\(error)）")
    exit(1)
}

// 送ったもの・受けたもの・出来事の記録（~/Documents/drone_logs/日時.d1log）
let flightLog: FlightLogWriter? = {
    let dir = FileManager.default.homeDirectoryForCurrentUser
        .appendingPathComponent("Documents/drone_logs", isDirectory: true)
    do {
        let w = try FlightLogWriter(directory: dir)
        print("[GSLink] 記録：\(w.url.path)")
        w.event("通信係を起動")
        return w
    } catch {
        print("[GSLink] 記録のファイルを作れません（\(error)）。記録なしで続けます")
        return nil
    }
}()

/// 出来事を画面のログ（標準出力）と記録ファイルの両方に残す。
func note(_ text: String) {
    print("[GSLink] \(text)")
    flightLog?.event(text)
}

// 裏に回っていてもコントローラーの入力を受け取る（設計メモ3章、案A）。
GCController.shouldMonitorBackgroundEvents = true

// 設定係（機体の設定 TCP。自分のスレッドで動く）。知らせは画面へ、送受信は記録へ
let paramClient = ParamClient(
    publish: { params in
        if let data = LinkCoding.encode(UIMessage.params(params)) {
            statusSocket.send(data, toPort: LinkPorts.uiStatus)
        }
    },
    record: { entry, data in flightLog?.append(entry, data) },
    note: { note($0) }
)

/// 状態はすべて `queue` の上だけで読み書きする。
final class LinkService {
    let queue = DispatchQueue(label: "gslink.control", qos: .userInteractive)
    private var timer: DispatchSourceTimer?
    private var pilot = Pilot()
    private var controller: GCController?
    private var disconnects: UInt32 = 0
    private var seq: UInt32 = 0
    private let startTime = DispatchTime.now().uptimeNanoseconds
    private var lastTickNanos: UInt64 = 0
    private var nextDueNanos: UInt64 = 0
    private var maxLateMs: Double = 0
    private var lastEstopLatched = false

    // 機体とのやり取り
    private var droneHost: String?
    private var packetSeq: UInt32 = 0
    private var drone = DroneLinkStatus()
    private var lastLogNanos: UInt64?
    private var lastRecordSeq: UInt32?
    private var recordStride: UInt32 = 1

    /// 操縦を送っていない間に「見ているだけ」を送る間隔（50Hz の 10 回に 1 回＝5Hz）
    private let watchEveryTicks: UInt32 = 10

    func start() {
        NotificationCenter.default.addObserver(
            forName: .GCControllerDidConnect, object: nil, queue: .main
        ) { [weak self] note in
            guard let self, let c = note.object as? GCController else { return }
            self.queue.async { self.attach(c) }
        }
        NotificationCenter.default.addObserver(
            forName: .GCControllerDidDisconnect, object: nil, queue: .main
        ) { [weak self] note in
            guard let self, let c = note.object as? GCController else { return }
            self.queue.async { self.detach(c) }
        }
        if let first = GCController.controllers().first(where: { $0.extendedGamepad != nil }) {
            queue.async { self.attach(first) }
        }

        let interval = UInt64(ControlTiming.sendInterval * 1e9)
        let t = DispatchSource.makeTimerSource(flags: .strict, queue: queue)
        t.schedule(deadline: .now(), repeating: .nanoseconds(Int(interval)), leeway: .milliseconds(1))
        t.setEventHandler { [weak self] in self?.tick(interval: interval) }
        timer = t
        t.resume()
    }

    func clearEstop() {
        queue.async { self.pilot.clearEstop() }
    }

    func setDroneHost(_ host: String) {
        queue.async {
            let trimmed = host.trimmingCharacters(in: .whitespaces)
            if trimmed.isEmpty {
                if self.droneHost != nil { note("機体の IP を外しました。送信を止めます") }
                self.droneHost = nil
                paramClient.setHost(nil)
            } else if UDPSocket.isValidIPv4(trimmed) {
                if self.droneHost != trimmed { note("機体の IP：\(trimmed)") }
                self.droneHost = trimmed
                paramClient.setHost(trimmed)
            } else {
                print("[GSLink] 機体の IP として読めません：\(trimmed)")
            }
        }
    }

    /// 受信スレッドから呼ぶ。数えるのは queue の上で行う。
    func received(_ data: Data) {
        flightLog?.append(.received, data)
        let now = DispatchTime.now().uptimeNanoseconds
        queue.async { self.handleLog(data, at: now) }
    }

    private func handleLog(_ data: Data, at now: UInt64) {
        let records: [LogRecord]
        do {
            records = try Wire.decodeLog(data)
        } catch {
            drone.badPackets += 1
            return
        }
        drone.logPackets += 1
        drone.records += UInt64(records.count)
        lastLogNanos = now

        // 間引き（何件に1件送るか）があっても数え違えないよう、同じパケットの中の番号の差を刻みとして使う
        if records.count >= 2, records[1].seq > records[0].seq {
            recordStride = records[1].seq - records[0].seq
        }
        for rec in records {
            if let last = lastRecordSeq {
                if rec.seq > last {
                    let steps = (rec.seq - last) / max(recordStride, 1)
                    if steps > 1 { drone.missingRecords += UInt64(steps - 1) }
                } else {
                    // 番号が戻った＝機体が再起動した。数え直す
                    note("ログの通し番号が戻りました（\(last) → \(rec.seq)）。機体が再起動したようです")
                    paramClient.droneRebooted()
                }
            }
            lastRecordSeq = rec.seq
        }
        drone.latest = records.last
    }

    private func attach(_ c: GCController) {
        guard controller == nil, c.extendedGamepad != nil else { return }
        c.handlerQueue = queue
        controller = c
        note("コントローラーがつながりました: \(c.vendorName ?? "不明")")
    }

    private func detach(_ c: GCController) {
        guard controller === c else { return }
        controller = nil
        disconnects += 1
        pilot.resetForDisconnect()
        note("コントローラーが切れました（\(disconnects) 回目）。操縦の送信を止めます")
        // ほかにつながっているものがあれば使う
        if let other = GCController.controllers().first(where: { $0 !== c && $0.extendedGamepad != nil }) {
            attach(other)
        }
    }

    private func tick(interval: UInt64) {
        let now = DispatchTime.now().uptimeNanoseconds
        // 遅れの最大値。ゆっくり減らして「直近の最大」にする（約4秒で半分）
        let lateMs = (nextDueNanos != 0 && now > nextDueNanos) ? Double(now - nextDueNanos) / 1e6 : 0
        maxLateMs = max(maxLateMs * 0.9965, lateMs)
        nextDueNanos = now + interval
        let dt = lastTickNanos == 0 ? 0 : Float(Double(now - lastTickNanos) / 1e9)
        lastTickNanos = now

        var status = LinkStatus()
        seq &+= 1
        status.seq = seq
        status.uptime = Double(now - startTime) / 1e9
        status.controllerDisconnects = disconnects

        var command: ControlCommand?
        if let pad = controller?.extendedGamepad {
            status.controllerConnected = true
            status.controllerName = controller?.vendorName
            let snapshot = Self.snapshot(of: pad)
            status.pad = snapshot
            command = pilot.step(snapshot, dt: dt)
            status.command = command
        }
        status.estopLatched = pilot.estopLatched
        if pilot.estopLatched && !lastEstopLatched { note("非常停止の旗を立てました（B）") }
        lastEstopLatched = pilot.estopLatched

        sendToDrone(command)

        drone.host = droneHost
        drone.lastLogAge = lastLogNanos.map { now > $0 ? Double(now - $0) / 1e9 : 0 }
        status.drone = drone
        status.maxTickLateMs = maxLateMs
        status.logFile = flightLog?.url.path

        if let data = LinkCoding.encode(UIMessage.status(status)) {
            statusSocket.send(data, toPort: LinkPorts.uiStatus)
        }
    }

    /// コントローラーがつながっていれば操縦を、いなければ 5Hz で「見ているだけ」を送る。
    /// 切断中に操縦を送らないので、機体は 500ms で通信途絶とみなし、非常時降下に入る（設計メモ3章）。
    private func sendToDrone(_ command: ControlCommand?) {
        guard let host = droneHost else {
            drone.sending = .nothing
            return
        }
        packetSeq &+= 1
        if let command {
            let packet = Wire.encodeControl(seq: packetSeq, command)
            droneSocket.send(packet, toHost: host, port: Wire.dronePort)
            flightLog?.append(.sent, packet)
            drone.controlSent += 1
            drone.sending = .control
        } else {
            drone.sending = .watch
            if seq % watchEveryTicks == 0 {
                let packet = Wire.encodeWatch(seq: packetSeq)
                droneSocket.send(packet, toHost: host, port: Wire.dronePort)
                flightLog?.append(.sent, packet)
            }
        }
    }

    private static func snapshot(of pad: GCExtendedGamepad) -> GamepadSnapshot {
        var s = GamepadSnapshot()
        s.leftX = pad.leftThumbstick.xAxis.value
        s.leftY = pad.leftThumbstick.yAxis.value
        s.rightX = pad.rightThumbstick.xAxis.value
        s.rightY = pad.rightThumbstick.yAxis.value
        s.buttonA = pad.buttonA.isPressed
        s.buttonB = pad.buttonB.isPressed
        s.buttonX = pad.buttonX.isPressed
        s.buttonY = pad.buttonY.isPressed
        s.leftShoulder = pad.leftShoulder.isPressed
        return s
    }
}

let service = LinkService()
service.start()
paramClient.start()

// 画面からの指示を待つ（専用スレッド。受信で止まっても 50Hz の周期には影響しない）
let requestThread = Thread {
    while true {
        guard let data = requestSocket.receive(),
              let request = LinkCoding.decode(LinkRequest.self, from: data) else { continue }
        switch request {
        case .shutdown:
            note("画面から終了の指示を受けました")
            flightLog?.flush()
            exit(0)
        case .clearEstop:
            note("非常停止の旗を下ろします（画面の操作）")
            service.clearEstop()
        case .setDroneHost(let host):
            service.setDroneHost(host)
        case .readParams(let ids):
            paramClient.read(ids)
        case .writeParams(let writes):
            note("画面からパラメータの変更 \(writes.count) 件")
            paramClient.write(writes)
        case .acknowledgeReboot:
            paramClient.acknowledgeReboot()
        }
    }
}
requestThread.name = "gslink.requests"
requestThread.start()

// 機体からのログを待つ（専用スレッド）
let droneThread = Thread {
    while true {
        guard let packet = droneSocket.receiveFrom() else { continue }
        service.received(packet.data)
    }
}
droneThread.name = "gslink.drone"
droneThread.start()

print("[GSLink] 起動しました（\(Int(ControlTiming.sendHz))Hz）")

// GameController はコントローラーの接続をメインの RunLoop で知らせるので、
// dispatchMain() ではなくアプリとして RunLoop を回す。画面・Dock のアイコンは出さない。
let app = NSApplication.shared
app.setActivationPolicy(.prohibited)
app.run()
