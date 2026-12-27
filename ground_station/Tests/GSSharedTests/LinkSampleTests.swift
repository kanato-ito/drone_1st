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
    }

    func testRequests() throws {
        try check("request_shutdown", LinkRequest.shutdown)
        try check("request_clear_estop", LinkRequest.clearEstop)
        try check("request_set_drone_host", LinkRequest.setDroneHost("192.168.1.50"))
        try check("request_start_recording", LinkRequest.startRecording)
        try check("request_stop_recording", LinkRequest.stopRecording)
        try check("request_exit_with_screen", LinkRequest.exitWithScreen(pid: 1234))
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
