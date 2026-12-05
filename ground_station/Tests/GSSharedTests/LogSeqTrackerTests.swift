import XCTest
@testable import GSShared

final class LogSeqTrackerTests: XCTestCase {
    private func packet(_ start: UInt32, count: UInt32 = 8, stride: UInt32 = 1) -> [UInt32] {
        (0..<count).map { start + $0 * stride }
    }

    func testFirstPacketIsFresh() {
        var t = LogSeqTracker()
        XCTAssertEqual(t.accept(packet(139_561)), .fresh(missing: 0))
        XCTAssertEqual(t.lastSeq, 139_568)
    }

    /// 2026-12-05 実機：同じパケットがバイト単位で 2 回届いた。再起動とみなさない
    func testIdenticalPacketTwiceIsDuplicate() {
        var t = LogSeqTracker()
        XCTAssertEqual(t.accept(packet(139_561)), .fresh(missing: 0))
        XCTAssertEqual(t.accept(packet(139_561)), .duplicate)
        XCTAssertEqual(t.accept(packet(139_569)), .fresh(missing: 0))
        XCTAssertEqual(t.lastSeq, 139_576)
    }

    func testOlderPacketArrivingLateIsDuplicate() {
        var t = LogSeqTracker()
        _ = t.accept(packet(100))
        _ = t.accept(packet(108))
        XCTAssertEqual(t.accept(packet(100)), .duplicate)
        XCTAssertEqual(t.lastSeq, 115)
    }

    func testPartialOverlapCountsNoMissing() {
        var t = LogSeqTracker()
        _ = t.accept(packet(100))           // 100...107
        XCTAssertEqual(t.accept(packet(104)), .fresh(missing: 0))  // 104...111
        XCTAssertEqual(t.lastSeq, 111)
    }

    func testGapCountsMissingRecords() {
        var t = LogSeqTracker()
        _ = t.accept(packet(100))           // 100...107
        XCTAssertEqual(t.accept(packet(124)), .fresh(missing: 16))  // 108...123 が抜けた
    }

    func testGapWithDecimationUsesStride() {
        var t = LogSeqTracker()
        _ = t.accept(packet(0, stride: 4))   // 0,4,...,28
        XCTAssertEqual(t.stride, 4)
        XCTAssertEqual(t.accept(packet(32, stride: 4)), .fresh(missing: 0))
        // 64 から：32..60 の次（64）が来るはずが 96 から来た → 64,68,...,92 の 8 件が抜けた
        XCTAssertEqual(t.accept(packet(96, stride: 4)), .fresh(missing: 8))
    }

    func testBigBackJumpIsReboot() {
        var t = LogSeqTracker()
        _ = t.accept(packet(27_000_000))
        XCTAssertEqual(t.accept(packet(9)), .rebooted(from: 27_000_007))
        XCTAssertEqual(t.lastSeq, 16)
        XCTAssertEqual(t.accept(packet(17)), .fresh(missing: 0))
    }

    func testSmallBackJumpAtLimitIsStillDuplicate() {
        var t = LogSeqTracker()
        _ = t.accept(packet(2_000))         // last 2007
        XCTAssertEqual(t.accept([1_007]), .duplicate)   // 戻り 1000 ちょうど
        XCTAssertEqual(t.accept([1_006]), .rebooted(from: 2_007))
    }

    func testEmptyPacketIsIgnored() {
        var t = LogSeqTracker()
        XCTAssertEqual(t.accept([]), .duplicate)
        XCTAssertNil(t.lastSeq)
    }
}
