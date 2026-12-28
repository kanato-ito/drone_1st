import XCTest
@testable import GSShared

/// 画面（C++ の console）が読み書きする JSON の見本。console の試験も同じファイルを使う。
/// 形を変えたときは、次で見本を作り直してから、両方の試験を通す：
///   UPDATE_LINK_SAMPLES=1 swift test --filter LinkSampleTests
final class LinkSampleTests: XCTestCase {
    private let folder = URL(fileURLWithPath: #filePath)
        .deletingLastPathComponent() // GSSharedTests
        .deletingLastPathComponent() // Tests
        .deletingLastPathComponent() // ground_station
        .appendingPathComponent("console/tests/samples")

    func testStatus() throws {
        try check("status_flight", UIMessage.status(flight()))
        try check("status_empty", UIMessage.status(LinkStatus()))
        try check("status_estop", UIMessage.status(estop()))
    }

    func testParams() throws {
        var p = ParamStatus()
        p.connection = .connected
        p.host = "192.168.1.50"
        p.inFlight = 2
        var limit = ParamEntry()
        limit.value = 0.5
        limit.lastWrite = ParamWriteResult(requested: 0.5, resultCode: 0, serial: 3)
        var low = ParamEntry()
        low.value = 3.7
        var unread = ParamEntry()
        unread.pending = true
        p.entries = [53: limit, 120: low, 100: unread]
        try check("params_connected", UIMessage.params(p))

        var failed = ParamStatus()
        failed.connection = .failed("つながりません")
        try check("params_failed", UIMessage.params(failed))

        // 機体が再起動したあと。拒否・返事なし・読めない項目を1つずつ入れる
        var rebooted = ParamStatus()
        rebooted.connection = .connecting
        rebooted.host = "127.0.0.1"
        rebooted.droneRebooted = true
        rebooted.queued = 3
        var rejected = ParamEntry()
        rejected.value = 0.8
        rejected.lastWrite = ParamWriteResult(requested: 0.9, resultCode: 1, serial: 7)
        var lost = ParamEntry()
        lost.lastWrite = ParamWriteResult(requested: 1.5, message: "接続が切れたので送っていません", serial: 8)
        var broken = ParamEntry()
        broken.readError = "拒否：範囲外か、条件に合いません"
        rebooted.entries = [20: rejected, 21: lost, 150: broken]
        try check("params_rebooted", UIMessage.params(rebooted))
    }

    /// 項目の表。C++ は同じ表を手で書いているので、番号・名前・型・既定値・単位と、条件の境目での判定を突き合わせる。
    func testParamTable() throws {
        let sample = TableSample(
            items: ParamTable.all.map { def in
                TableSample.Item(id: def.id, key: def.key, kind: def.kind, defaultValue: def.defaultValue, unit: def.unit,
                                 accepted: Self.probes.filter { def.accepts($0) },
                                 refused: Self.probes.filter { !def.accepts($0) })
            },
            sets: Self.relationProbes().map { changes in
                var values = ParamTable.defaults
                for c in changes { values[c.id] = c.value }
                return TableSample.Changes(changes: changes, valid: ParamTable.isValid(values))
            })
        try check("param_table", sample)
    }

    private struct TableSample: Codable {
        struct Item: Codable {
            var id: UInt16
            var key: String
            var kind: ParamKind
            var defaultValue: Float
            var unit: String
            var accepted: [Float]
            var refused: [Float]
        }
        /// 既定値から changes だけ変えた組が、機体の条件（項目どうしの条件も）を満たすか
        struct Changes: Codable {
            var changes: [ParamWrite]
            var valid: Bool
        }
        var items: [Item]
        var sets: [Changes]
    }

    /// 条件の境目と、そのすぐ隣の値
    private static let probes: [Float] = {
        let edges: [Float] = [0, 1, 20, 100, 1000, .pi, 65_535]
        let near = edges.flatMap { [$0.nextDown, $0, $0.nextUp] }
        return near + [-1, 0.5, 1.5, 2, 19, 21, 99, 101, 999, 1001, 65_534, 65_536, 4_294_967_040, 4_294_967_296]
    }()

    /// 項目どうしの条件の境目：等しい・すぐ下・すぐ上
    private static func relationProbes() -> [[ParamWrite]] {
        var pairs: [(UInt16, UInt16)] = [(100, 101), (125, 124), (125, 120), (120, 124)]
        for rate in [false, true] {
            for axis in 0..<3 {
                pairs.append((ParamTable.pidID(rate: rate, axis: axis, term: 3), ParamTable.pidID(rate: rate, axis: axis, term: 4)))
            }
        }
        return [[]] + pairs.flatMap { small, large -> [[ParamWrite]] in
            let limit = ParamTable.defaults[large]!
            return [limit.nextDown, limit, limit.nextUp].map { [ParamWrite(id: small, value: $0)] }
        }
    }

    /// 保存した値の組。Swift が書いたものを C++ が、C++ が書いたもの（param_set_cpp）を Swift が読めること。
    func testParamSet() throws {
        let set = ParamSet(name: "試験台1", savedAt: Date(timeIntervalSince1970: 1_700_000_000), items: [
            .init(id: 20, key: "pid.rate[roll].kp", value: 0.9),
            .init(id: 102, key: "safety.comm_timeout_ms", value: 500),
        ])
        let url = folder.appendingPathComponent("param_set.json")
        if ProcessInfo.processInfo.environment["UPDATE_LINK_SAMPLES"] != nil {
            try set.encoded().write(to: url)
        }
        XCTAssertEqual(try ParamSet.decode(Data(contentsOf: url)), set)
        XCTAssertEqual(try ParamSet.decode(Data(contentsOf: folder.appendingPathComponent("param_set_cpp.json"))), set)
    }

    func testRequests() throws {
        try check("request_shutdown", LinkRequest.shutdown)
        try check("request_clear_estop", LinkRequest.clearEstop)
        try check("request_set_drone_host", LinkRequest.setDroneHost("192.168.1.50"))
        try check("request_use_a_for_screen", LinkRequest.useAForScreen(true))
        try check("request_start_recording", LinkRequest.startRecording)
        try check("request_stop_recording", LinkRequest.stopRecording)
        try check("request_exit_with_screen", LinkRequest.exitWithScreen(pid: 1234))
        try check("request_read_params", LinkRequest.readParams([]))
        try check("request_write_params", LinkRequest.writeParams([ParamWrite(id: 20, value: 0.9), ParamWrite(id: 102, value: 400)]))
        try check("request_acknowledge_reboot", LinkRequest.acknowledgeReboot)
    }

    /// 飛行中・記録中・コントローラーあり
    private func flight() -> LinkStatus {
        var s = LinkStatus()
        s.seq = 1000
        s.uptime = 20
        s.controllerConnected = true
        s.controllerName = "Xbox Wireless Controller"
        s.controllerDisconnects = 1
        s.pad.leftX = -0.25
        s.pad.rightY = 0.5
        s.pad.buttonA = true
        s.pad.rightShoulder = true
        s.pad.dpadLeft = true
        s.pad.buttonX = true
        s.screenButtonA = true
        s.pad.leftTrigger = 0.25
        s.pad.rightTrigger = 0.75
        var c = ControlCommand()
        c.roll = 0.125
        c.throttle = 0.5
        c.flags = [.armRequest, .takeoverPID]
        s.command = c
        s.maxTickLateMs = 1.5
        s.drone.host = "192.168.1.50"
        s.drone.sending = .control
        s.drone.controlSent = 900
        s.drone.logPackets = 2000
        s.drone.records = 16000
        s.drone.badPackets = 1
        s.drone.missingRecords = 8
        s.drone.duplicatePackets = 2
        s.drone.lastLogAge = 0.0625
        s.drone.latest = record(state: 3)
        s.recording = RecordingStatus(active: true, file: "/tmp/a.d1log", seconds: 65.5, bytes: 2_500_000)
        return s
    }

    /// 非常停止のあと。操縦は送っておらず、記録は書けなくて止まった
    private func estop() -> LinkStatus {
        var s = LinkStatus()
        s.seq = 2000
        s.estopLatched = true
        s.drone.host = "127.0.0.1"
        s.drone.sending = .watch
        s.drone.lastLogAge = 0
        var r = record(state: 5)
        r.estopReason = 5
        r.descentReason = 1
        r.takeoverReason = 6
        s.drone.latest = r
        s.recording = RecordingStatus(error: "記録を書けなくなったので止めました（空きがありません）")
        return s
    }

    private func record(state: UInt8) -> LogRecord {
        var r = LogRecord()
        r.seq = 16000
        r.droppedTotal = 4
        r.procUs = 190
        r.int1Missed = 3
        r.batteryMv = 3900
        r.state = state
        r.activeController = 1
        r.flags = (LogFlags.motorsOn.rawValue | LogFlags.mixerSaturated.rawValue)
        r.attitude = [0.25, -0.125, 1.5]
        r.targetAttitude = [0.5, 0, -1.5]
        r.duty = [0.125, 0.25, 0.375, 0.5]
        return r
    }

    /// 書き出した JSON が見本と同じ中身か（項目の順番は毎回変わるので、文字ではなく中身で比べる）。
    /// Swift で読み戻しても変わらないことも確かめる。
    private func check<T: Codable>(_ name: String, _ value: T) throws {
        let url = folder.appendingPathComponent(name + ".json")
        let data = try XCTUnwrap(LinkCoding.encode(value))
        if ProcessInfo.processInfo.environment["UPDATE_LINK_SAMPLES"] != nil {
            try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
            try data.write(to: url)
        }
        let sample = try Data(contentsOf: url)
        XCTAssertEqual(try json(sample), try json(data), name)
        let decoded = try XCTUnwrap(LinkCoding.decode(T.self, from: sample), name)
        XCTAssertEqual(try json(XCTUnwrap(LinkCoding.encode(decoded))), try json(data), name)
    }

    private func json(_ data: Data) throws -> NSDictionary {
        let object = try XCTUnwrap(JSONSerialization.jsonObject(with: data) as? [String: Any])
        return Self.sortedEntries(object) as NSDictionary
    }

    /// パラメータの entries は [ID, 様子, ID, 様子, …] の並びで、ID の順番は毎回変わる。比べられるように表に直す。
    private static func sortedEntries(_ object: [String: Any]) -> [String: Any] {
        var result: [String: Any] = [:]
        for (key, value) in object {
            if key == "entries", let list = value as? [Any] {
                var table: [String: Any] = [:]
                for i in stride(from: 0, to: list.count - 1, by: 2) { table["\(list[i])"] = list[i + 1] }
                result[key] = table
            } else if let child = value as? [String: Any] {
                result[key] = sortedEntries(child)
            } else {
                result[key] = value
            }
        }
        return result
    }
}
