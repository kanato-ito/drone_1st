// 通信係（GSLink）：画面とは別のプロセスで動き、コントローラーを読んで 50Hz で指令を作る。
// 画面が固まったり落ちたりしても、ここは止まらない（設計メモ2章）。
// いまは指令を画面に知らせるだけ。機体へ送るのはステップ4（パケットの形式が決まってから）。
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
do {
    statusSocket = try UDPSocket(bindPort: nil)
} catch {
    print("[GSLink] 送信用ソケットを作れません（\(error)）")
    exit(1)
}

// 裏に回っていてもコントローラーの入力を受け取る（設計メモ3章、案A）。
GCController.shouldMonitorBackgroundEvents = true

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

    private func attach(_ c: GCController) {
        guard controller == nil, c.extendedGamepad != nil else { return }
        c.handlerQueue = queue
        controller = c
        print("[GSLink] コントローラーがつながりました: \(c.vendorName ?? "不明")")
    }

    private func detach(_ c: GCController) {
        guard controller === c else { return }
        controller = nil
        disconnects += 1
        pilot.resetForDisconnect()
        print("[GSLink] コントローラーが切れました（\(disconnects) 回目）。送信を止めます")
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

        if let pad = controller?.extendedGamepad {
            status.controllerConnected = true
            status.controllerName = controller?.vendorName
            let snapshot = Self.snapshot(of: pad)
            status.pad = snapshot
            status.command = pilot.step(snapshot, dt: dt)
            // TODO(ステップ4): ここで機体へ操縦パケットを UDP で送る
        }
        status.estopLatched = pilot.estopLatched
        status.maxTickLateMs = maxLateMs

        if let data = LinkCoding.encode(status) {
            statusSocket.send(data, toPort: LinkPorts.uiStatus)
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

// 画面からの指示を待つ（専用スレッド。受信で止まっても 50Hz の周期には影響しない）
let requestThread = Thread {
    while true {
        guard let data = requestSocket.receive(),
              let request = LinkCoding.decode(LinkRequest.self, from: data) else { continue }
        switch request {
        case .shutdown:
            print("[GSLink] 画面から終了の指示を受けました")
            exit(0)
        case .clearEstop:
            print("[GSLink] 非常停止の旗を下ろします")
            service.clearEstop()
        }
    }
}
requestThread.name = "gslink.requests"
requestThread.start()

print("[GSLink] 起動しました（\(Int(ControlTiming.sendHz))Hz）")

// GameController はコントローラーの接続をメインの RunLoop で知らせるので、
// dispatchMain() ではなくアプリとして RunLoop を回す。画面・Dock のアイコンは出さない。
let app = NSApplication.shared
app.setActivationPolicy(.prohibited)
app.run()
