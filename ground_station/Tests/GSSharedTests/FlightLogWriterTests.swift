import XCTest
@testable import GSShared

final class FlightLogWriterTests: XCTestCase {
    func testWritesAndReadsBack() throws {
        let dir = FileManager.default.temporaryDirectory.appendingPathComponent("d1log-\(UUID().uuidString)")
        defer { try? FileManager.default.removeItem(at: dir) }
        let writer = try FlightLogWriter(directory: dir, now: Date(timeIntervalSince1970: 0))
        let control = Wire.encodeControl(seq: 1, ControlCommand())
        let t0 = Date(timeIntervalSince1970: 1_700_000_000.25)
        writer.append(.sent, control, at: t0)
        writer.event("コントローラーが切れました", at: t0.addingTimeInterval(1))
        writer.flush()

        let entries = try XCTUnwrap(FlightLogWriter.read(Data(contentsOf: writer.url)))
        XCTAssertEqual(entries.count, 2)
        XCTAssertEqual(entries[0].entry, FlightLogWriter.Entry.sent.rawValue)
        XCTAssertEqual(entries[0].payload, control)
        XCTAssertEqual(entries[0].time, 1_700_000_000_250_000_000)
        XCTAssertEqual(entries[1].entry, FlightLogWriter.Entry.event.rawValue)
        XCTAssertEqual(String(decoding: entries[1].payload, as: UTF8.self), "コントローラーが切れました")
        XCTAssertTrue(writer.url.lastPathComponent.hasSuffix(".d1log"))
    }
}
