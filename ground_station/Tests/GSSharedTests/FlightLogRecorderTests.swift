import XCTest
@testable import GSShared

final class FlightLogRecorderTests: XCTestCase {
    private var dir: URL!

    override func setUp() {
        dir = FileManager.default.temporaryDirectory.appendingPathComponent("d1log-\(UUID().uuidString)")
    }

    override func tearDown() {
        try? FileManager.default.removeItem(at: dir)
    }

    private func events(_ path: String) throws -> [String] {
        let entries = try XCTUnwrap(FlightLogWriter.read(Data(contentsOf: URL(fileURLWithPath: path))))
        return entries.filter { $0.entry == FlightLogWriter.Entry.event.rawValue }
            .map { String(decoding: $0.payload, as: UTF8.self) }
    }

    func testMakesNoFileUntilStarted() {
        let rec = FlightLogRecorder(directory: dir)
        rec.event("始める前")
        rec.append(.sent, Data([1]))
        XCTAssertFalse(FileManager.default.fileExists(atPath: dir.path))
        XCTAssertEqual(rec.status(), RecordingStatus())
        XCTAssertNil(rec.stop(reason: "試験"))
    }

    func testRecordsOnlyBetweenStartAndStop() throws {
        let rec = FlightLogRecorder(directory: dir)
        rec.event("前")
        let t0 = Date()
        XCTAssertTrue(rec.start(now: t0))
        XCTAssertFalse(rec.start(now: t0), "記録中の開始は何もしない")
        rec.event("中")
        XCTAssertTrue(rec.status().active)
        let path = try XCTUnwrap(rec.stop(reason: "試験", now: t0.addingTimeInterval(3)))
        rec.event("後")

        XCTAssertEqual(try events(path), ["記録を開始", "中", "記録を停止（試験）"])
        let s = rec.status()
        XCTAssertFalse(s.active)
        XCTAssertEqual(s.file, path)
        XCTAssertEqual(s.seconds, 3, accuracy: 0.001)
        XCTAssertNil(s.error)
        let size = try XCTUnwrap(FileManager.default.attributesOfItem(atPath: path)[.size] as? NSNumber)
        XCTAssertEqual(s.bytes, size.uint64Value)
    }

    func testRestartInSameSecondMakesNewFile() throws {
        let rec = FlightLogRecorder(directory: dir)
        let t = Date(timeIntervalSince1970: 1_700_000_000)
        rec.start(now: t)
        rec.event("1本目")
        let first = try XCTUnwrap(rec.stop(reason: "試験", now: t))
        rec.start(now: t)
        let second = try XCTUnwrap(rec.stop(reason: "試験", now: t))
        XCTAssertNotEqual(first, second)
        XCTAssertTrue(try events(first).contains("1本目"))
    }

    func testReportsWhenFileCannotBeMade() throws {
        // 保存先と同じ名前のファイルがあって、フォルダを作れない
        try Data().write(to: dir)
        let rec = FlightLogRecorder(directory: dir)
        XCTAssertFalse(rec.start())
        XCTAssertFalse(rec.status().active)
        XCTAssertNotNil(rec.status().error)
    }
}
