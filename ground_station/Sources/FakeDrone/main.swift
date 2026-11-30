// にせの機体（FakeDrone）：本物の機体の代わりに 127.0.0.1:47001 で操縦を受け、ログを返す。
// 操縦アプリの送受信と表示を、機体なしで確かめるための道具。物理は入っていない。
//
// 状態の移り方はファーム（設計メモ5章）をまねた簡略版：
//   通信待機 →（最初の操縦）→ 飛行指示待機 →（アーム要求の 0→1、スロットル 0.05 以下）→ 飛行
//   飛行 →（ディスアーム）→ 飛行指示待機、（操縦が 500ms 来ない）→ 非常時降下 →（3 秒）→ 非常停止
//   どこでも非常停止の旗 → 非常停止
//
// 使い方：.build/debug/FakeDrone [--drop 5]   （--drop はログを捨てる割合 [%]。欠落の数え方の確認用）
import Foundation
import GSShared

setvbuf(stdout, nil, _IOLBF, 0)

var dropPercent = 0.0
if let i = CommandLine.arguments.firstIndex(of: "--drop"), i + 1 < CommandLine.arguments.count {
    dropPercent = Double(CommandLine.arguments[i + 1]) ?? 0
}

let socket: UDPSocket
do {
    socket = try UDPSocket(bindPort: Wire.dronePort)
} catch {
    print("[FakeDrone] ポート \(Wire.dronePort) を取れません（\(error)）")
    exit(1)
}

enum State: UInt8 { case boot = 0, waitComm, standby, flight, descent, estop }

final class FakeDrone {
    let queue = DispatchQueue(label: "fakedrone", qos: .userInteractive)
    private var timer: DispatchSourceTimer?

    private var state: State = .waitComm
    private var estopReason: UInt8 = 0
    private var descentReason: UInt8 = 0
    private var takeoverReason: UInt8 = 0
    private var replyHost: String?
    private var command = ControlCommand()
    private var lastControlNanos: UInt64?
    private var prevArm = false
    private var descentStartNanos: UInt64 = 0

    private var attitude: [Float] = [0, 0, 0]
    private var recordSeq: UInt32 = 0
    private var cycleUs: UInt32 = 0
    private var dropped: UInt64 = 0

    private let cyclePerSecond = 940.0
    private let recordsPerPacket = 8

    func start() {
        let interval = Double(recordsPerPacket) / cyclePerSecond
        let t = DispatchSource.makeTimerSource(flags: .strict, queue: queue)
        t.schedule(deadline: .now(), repeating: interval, leeway: .milliseconds(1))
        t.setEventHandler { [weak self] in self?.emit(dt: Float(interval)) }
        timer = t
        t.resume()
    }

    func received(_ data: Data, from host: String) {
        let now = DispatchTime.now().uptimeNanoseconds
        queue.async { self.handle(data, host: host, now: now) }
    }

    private func handle(_ data: Data, host: String, now: UInt64) {
        guard let kind = Wire.peekKind(data) else { return }
        switch kind {
        case Wire.Kind.control.rawValue:
            guard let decoded = try? Wire.decodeControl(data) else { return }
            let cmd = decoded.command
            replyHost = host
            command = cmd
            lastControlNanos = now
            onControl(cmd)
        case Wire.Kind.watch.rawValue:
            // 送り先の記録にだけ使い、通信途絶の判定には数えない
            if data.count == Wire.watchSize { replyHost = host }
        default:
            return
        }
    }

    private func onControl(_ cmd: ControlCommand) {
        let arm = cmd.flags.contains(.armRequest)
        defer { prevArm = arm }

        if cmd.flags.contains(.estop), state != .estop {
            enterEstop(5) // 操縦者の非常停止
            return
        }
        switch state {
        case .waitComm:
            state = .standby
            print("[FakeDrone] 操縦が届きました → 飛行指示待機")
        case .standby:
            if arm && !prevArm && cmd.throttle <= 0.05 {
                state = .flight
                takeoverReason = 0
                print("[FakeDrone] アーム → 飛行")
            }
        case .flight:
            if cmd.flags.contains(.disarm) {
                state = .standby
                print("[FakeDrone] ディスアーム → 飛行指示待機")
            } else if cmd.flags.contains(.takeoverPID) {
                takeoverReason = 6 // 人の指示
            }
        default:
            break
        }
    }

    private func enterEstop(_ reason: UInt8) {
        state = .estop
        estopReason = reason
        print("[FakeDrone] 非常停止（理由 \(DroneText.estopReason(reason))）。戻るには FakeDrone を起動し直してください")
    }

    /// 8 周期ぶん進めて、ログを 1 パケット送る。
    private func emit(dt: Float) {
        let now = DispatchTime.now().uptimeNanoseconds
        let commAge = lastControlNanos.map { Double(now - $0) / 1e9 }

        switch state {
        case .standby:
            if let age = commAge, age > 0.5 {
                state = .waitComm
                print("[FakeDrone] 待機中に通信が途絶 → 通信待機")
            }
        case .flight:
            if let age = commAge, age > 0.5 {
                state = .descent
                descentReason = 1 // 通信途絶
                descentStartNanos = now
                print("[FakeDrone] 通信途絶 → 非常時降下")
            }
        case .descent:
            if Double(now - descentStartNanos) / 1e9 > 3 { enterEstop(7) } // 降下の時間切れ
        default:
            break
        }

        let spinning = (state == .flight && command.throttle > 0.05) || state == .descent
        let target: [Float] = state == .flight ? [command.roll, command.pitch, command.yaw] : [0, 0, attitude[2]]
        let rate = (0..<3).map { (target[$0] - attitude[$0]) / 0.2 }
        if spinning {
            for i in 0..<3 { attitude[i] += rate[i] * dt }
        } else {
            for i in 0..<2 { attitude[i] *= 0.9 }
        }
        let throttle: Float = state == .descent ? 0.3 : (state == .flight ? command.throttle : 0)
        let duty: Float = spinning ? min(throttle, 1) * 0.6 : 0

        var records: [LogRecord] = []
        for _ in 0..<recordsPerPacket {
            recordSeq &+= 1
            cycleUs &+= 1064
            var r = LogRecord()
            r.seq = recordSeq
            r.cycleStartUs = cycleUs
            r.droppedTotal = 0
            r.wakeLatencyUs = 12
            r.procUs = 190
            r.batteryMv = UInt16(4000 - Int(300 * duty))
            r.fifoWords = 16
            r.state = state.rawValue
            r.estopReason = estopReason
            r.descentReason = descentReason
            r.activeController = 0
            r.takeoverReason = takeoverReason
            r.flags = spinning ? LogFlags.motorsOn.rawValue : 0
            r.attitude = attitude
            r.rate = spinning ? rate : [0, 0, 0]
            r.targetAttitude = target
            r.targetThrust = throttle * 50
            r.output = [throttle * 50, 0, 0, 0]
            r.duty = [duty, duty, duty, duty]
            records.append(r)
        }

        guard let host = replyHost else { return }
        if dropPercent > 0, Double.random(in: 0..<100) < dropPercent {
            dropped += 1
            return
        }
        socket.send(Wire.encodeLog(records), toHost: host, port: Wire.logPort)
    }
}

let drone = FakeDrone()
drone.start()

let receiveThread = Thread {
    while true {
        guard let packet = socket.receiveFrom() else { continue }
        drone.received(packet.data, from: packet.host)
    }
}
receiveThread.start()

print("[FakeDrone] 127.0.0.1:\(Wire.dronePort) で操縦を待っています" + (dropPercent > 0 ? "（ログを \(dropPercent)% 捨てます）" : ""))
dispatchMain()
