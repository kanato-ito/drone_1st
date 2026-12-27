import Foundation
import GSShared

/// 設定係：機体の設定 TCP（47003）につなぎ、パラメータを読み書きする。
///
/// - 自分専用のスレッドで動く。50Hz の操縦の周期とは別なので、TCP が詰まっても操縦は止まらない
/// - つながったら全部を読み、機体の今の値を画面に知らせる。切れたら 2 秒ごとにつなぎ直す
/// - 変更はつながっているときだけ受ける。つながっていなければ、送らずに「つながっていません」と返す
///   （気づかないうちに後から値が変わるのを避けるため。設計メモ5章）
/// - 返事待ちは最大 4 件（機体は 1 周期に 4 件まで処理する）。2 秒返事が無ければ切ってつなぎ直す
/// - 送ったフレームと返事は飛行の記録に残す（種類 4・5）。変更の結果は出来事としても残す
final class ParamClient: @unchecked Sendable {
    static let maxInFlight = 4
    static let replyTimeout: TimeInterval = 2
    static let retryInterval: TimeInterval = 2
    static let connectTimeout: TimeInterval = 1

    private enum Message {
        case host(String?)
        case read([UInt16])
        case write([ParamWrite])
        case rebooted
        case acknowledgeReboot
        case recordSnapshot
    }

    private struct Job {
        enum Kind {
            case get
            case set(Float, serial: UInt32)
        }
        var kind: Kind
        var id: UInt16
        var sentAt = Date.distantPast
    }

    private let publish: (ParamStatus) -> Void
    private let record: (FlightLogWriter.Entry, Data) -> Void
    private let note: (String) -> Void

    private let lock = NSLock()
    private var inbox: [Message] = []

    // ここから下は設定係のスレッドだけが触る
    private var host: String?
    private var connection: TCPConnection?
    private var nextConnectAt = Date.distantPast
    private var lastFailure: String?
    private var rx: [UInt8] = []
    private var status = ParamStatus()
    private var queue: [Job] = []
    private var inFlight: [UInt32: Job] = [:]
    private var nextRequestID: UInt32 = 1
    private var writeSerial: UInt32 = 0
    private var lastPublished: ParamStatus?
    private var lastPublishAt = Date.distantPast

    init(publish: @escaping (ParamStatus) -> Void,
         record: @escaping (FlightLogWriter.Entry, Data) -> Void,
         note: @escaping (String) -> Void) {
        self.publish = publish
        self.record = record
        self.note = note
    }

    func start() {
        let t = Thread { [self] in
            while true { step() }
        }
        t.name = "gslink.params"
        t.qualityOfService = .utility
        t.start()
    }

    // MARK: - ほかのスレッドから呼ぶ

    func setHost(_ host: String?) { post(.host(host)) }
    func read(_ ids: [UInt16]) { post(.read(ids)) }
    func write(_ writes: [ParamWrite]) { post(.write(writes)) }
    /// ログの通し番号が戻った（機体が再起動した）
    func droneRebooted() { post(.rebooted) }
    func acknowledgeReboot() { post(.acknowledgeReboot) }
    /// 分かっている機体の値を、出来事として記録に残す（記録の始めに呼ぶ）
    func recordSnapshot() { post(.recordSnapshot) }

    private func post(_ m: Message) {
        lock.lock()
        inbox.append(m)
        lock.unlock()
    }

    // MARK: - 設定係のスレッド

    private func step() {
        lock.lock()
        let messages = inbox
        inbox.removeAll()
        lock.unlock()
        for m in messages { apply(m) }

        guard let host else {
            publishIfNeeded()
            Thread.sleep(forTimeInterval: 0.1)
            return
        }
        if connection == nil {
            guard Date() >= nextConnectAt else {
                publishIfNeeded()
                Thread.sleep(forTimeInterval: 0.1)
                return
            }
            connect(to: host)
            publishIfNeeded()
            return
        }
        sendQueued()
        expireOld()
        receiveReplies()
        publishIfNeeded()
    }

    private func apply(_ m: Message) {
        switch m {
        case .host(let h):
            guard h != host else { return }
            disconnect(reason: nil)
            host = h
            status = ParamStatus()
            status.host = h
            status.connection = h == nil ? .noHost : .connecting
            nextConnectAt = .distantPast
            lastFailure = nil

        case .read(let ids):
            guard connection != nil else { return } // つながったときに全部読むので、ここでは捨てる
            enqueueReads(ids.isEmpty ? ParamTable.all.map(\.id) : ids)

        case .write(let writes):
            for w in writes {
                writeSerial &+= 1
                var e = status.entries[w.id] ?? ParamEntry()
                if connection == nil {
                    e.lastWrite = ParamWriteResult(requested: w.value, message: "機体とつながっていないので送っていません", serial: writeSerial)
                } else {
                    e.lastWrite = ParamWriteResult(requested: w.value, message: "送信待ち", serial: writeSerial)
                    e.pending = true
                    queue.append(Job(kind: .set(w.value, serial: writeSerial), id: w.id))
                }
                status.entries[w.id] = e
            }

        case .rebooted:
            status.droneRebooted = true
            for id in status.entries.keys {
                status.entries[id]?.value = nil
            }
            // 機体の TCP は再起動で消えているので、すぐつなぎ直して読み直す
            if connection != nil {
                disconnect(reason: "機体が再起動したので、設定の接続をつなぎ直します")
            }
            nextConnectAt = .distantPast

        case .acknowledgeReboot:
            status.droneRebooted = false

        case .recordSnapshot:
            // 機体へは読みに行かない（飛行中に始めても、機体の仕事を増やさない）
            var known = 0
            for p in ParamTable.all {
                guard let value = status.entries[p.id]?.value else { continue }
                record(.event, Data("機体の設定 \(p.key) = \(value)".utf8))
                known += 1
            }
            record(.event, Data("機体の設定：\(ParamTable.all.count) 件のうち \(known) 件が分かっている".utf8))
        }
    }

    private func enqueueReads(_ ids: [UInt16]) {
        for id in ids {
            let already = queue.contains { job in
                if case .get = job.kind { return job.id == id }
                return false
            }
            if already { continue }
            queue.append(Job(kind: .get, id: id))
            var e = status.entries[id] ?? ParamEntry()
            e.pending = true
            status.entries[id] = e
        }
    }

    private func connect(to host: String) {
        status.connection = .connecting
        publishIfNeeded()
        do {
            let c = try TCPConnection.connect(host: host, port: ParamWire.port, timeout: Self.connectTimeout)
            connection = c
            rx.removeAll()
            status.connection = .connected
            lastFailure = nil
            note("設定の接続：\(host):\(ParamWire.port)")
            enqueueReads(ParamTable.all.map(\.id))
        } catch {
            let reason = "\(error)"
            status.connection = .failed(reason)
            nextConnectAt = Date().addingTimeInterval(Self.retryInterval)
            if lastFailure != reason {
                note("設定の接続に失敗：\(host):\(ParamWire.port)（\(reason)）。\(Int(Self.retryInterval)) 秒ごとに試します")
                lastFailure = reason
            }
        }
    }

    /// 接続を閉じ、返事待ち・順番待ちの要求を「届いたか分からない／送っていない」として片づける。
    private func disconnect(reason: String?) {
        guard let c = connection else { return }
        c.close()
        connection = nil
        rx.removeAll()
        let sent = Array(inFlight.values)
        let waiting = queue
        inFlight.removeAll()
        queue.removeAll()
        for job in sent { finish(job, message: "接続が切れたので、届いたか分かりません") }
        for job in waiting { finish(job, message: "接続が切れたので送っていません") }
        if let reason {
            status.connection = .failed(reason)
            note(reason)
        }
        nextConnectAt = Date().addingTimeInterval(Self.retryInterval)
    }

    private func finish(_ job: Job, message: String) {
        var e = status.entries[job.id] ?? ParamEntry()
        switch job.kind {
        case .get:
            e.readError = message
        case .set(let value, let serial):
            e.lastWrite = ParamWriteResult(requested: value, message: message, serial: serial)
        }
        status.entries[job.id] = e
        refreshPending(job.id)
    }

    private func sendQueued() {
        while inFlight.count < Self.maxInFlight, !queue.isEmpty, let c = connection {
            var job = queue.removeFirst()
            let requestID = nextRequestID
            nextRequestID = nextRequestID &+ 1 == 0 ? 1 : nextRequestID &+ 1
            let frame: Data
            switch job.kind {
            case .get:
                frame = ParamWire.encodeGet(requestID: requestID, paramID: job.id)
            case .set(let value, _):
                frame = ParamWire.encodeSet(requestID: requestID, paramID: job.id, value: value)
            }
            job.sentAt = Date()
            inFlight[requestID] = job
            guard c.sendAll(frame) else {
                disconnect(reason: "設定を送れません（接続が切れました）")
                return
            }
            record(.tcpSent, frame)
        }
    }

    private func expireOld() {
        let now = Date()
        guard inFlight.values.contains(where: { now.timeIntervalSince($0.sentAt) > Self.replyTimeout }) else { return }
        disconnect(reason: "設定の返事が \(Int(Self.replyTimeout)) 秒ありません。つなぎ直します")
    }

    private func receiveReplies() {
        guard let c = connection else { return }
        switch c.receive(timeout: 0.05) {
        case .timeout:
            return
        case .closed:
            disconnect(reason: "機体が設定の接続を切りました（機体が再起動したか、ほかのプログラムがつないでいます）")
            return
        case .data(let d):
            rx += d
        }
        while true {
            switch ParamWire.parseReply(rx) {
            case .needMore:
                return
            case .bad:
                disconnect(reason: "設定の返事が壊れています。つなぎ直します")
                return
            case .frame(let reply, let consumed):
                record(.tcpReceived, Data(rx[0..<consumed]))
                rx.removeFirst(consumed)
                handle(reply)
            }
        }
    }

    private func handle(_ r: ParamWire.Reply) {
        guard let job = inFlight.removeValue(forKey: r.requestID) else { return }
        var e = status.entries[job.id] ?? ParamEntry()
        switch job.kind {
        case .get:
            if r.result == ParamWire.Result.accepted.rawValue {
                e.value = r.value
                e.readError = nil
            } else {
                e.readError = ParamWire.resultText(r.result)
            }
        case .set(let value, let serial):
            // 拒否でも、返事の値は機体の今の値
            e.value = r.value
            e.lastWrite = ParamWriteResult(requested: value, resultCode: r.result, serial: serial)
            let key = ParamTable.byID[job.id]?.key ?? "ID \(job.id)"
            note("設定 \(key) = \(value)：\(ParamWire.resultText(r.result))（機体の値 \(r.value)）")
        }
        status.entries[job.id] = e
        refreshPending(job.id)
    }

    private func refreshPending(_ id: UInt16) {
        let waiting = queue.contains { $0.id == id } || inFlight.values.contains { $0.id == id }
        status.entries[id]?.pending = waiting
    }

    /// 変わったらすぐ、変わらなくても 0.5 秒ごとに画面へ知らせる（画面を開き直しても追いつけるように）。
    private func publishIfNeeded() {
        status.inFlight = inFlight.count
        status.queued = queue.count
        let now = Date()
        guard status != lastPublished || now.timeIntervalSince(lastPublishAt) >= 0.5 else { return }
        publish(status)
        lastPublished = status
        lastPublishAt = now
    }
}
