import XCTest
@testable import GSShared

/// ファーム側と同じ固定ベクトル（firmware/test/test_comm_wire.c、tools/comm_check.py selftest）。
/// Swift とファームで、同じ値から同じバイト列になることを確かめる。
final class FirmwareVectorTests: XCTestCase {
    private static let control = "44310101443322110000803f000000c00000003f0000803e05000000a92e0de7"
    private static let watch = "443101030d0c0b0a81054cb2"
    private static let logPacket =
        "44310102010000000403020108070605090000000a000b000c00740e0d000e03000001001100cdcccc3dcdcc4c3e9a99993ecdcccc3e0000003f9a99193f3333333fcdcc4c3f6666663f0000803fcdcc8c3f9a99993f6666a63f3333b33f0000c03fcdcccc3f9a99d93f6666e63fc236a688"

    private func bytes(_ hex: String) -> Data {
        var out = Data()
        var i = hex.startIndex
        while i < hex.endIndex {
            let j = hex.index(i, offsetBy: 2)
            out.append(UInt8(hex[i..<j], radix: 16)!)
            i = j
        }
        return out
    }

    func testControlMatchesFirmware() throws {
        var c = ControlCommand()
        c.roll = 1.0
        c.pitch = -2.0
        c.yaw = 0.5
        c.throttle = 0.25
        c.flags = ControlFlags(rawValue: 5)
        XCTAssertEqual(Wire.encodeControl(seq: 0x1122_3344, c), bytes(Self.control))
        let (seq, back) = try Wire.decodeControl(bytes(Self.control))
        XCTAssertEqual(seq, 0x1122_3344)
        XCTAssertEqual(back, c)
    }

    func testWatchMatchesFirmware() {
        XCTAssertEqual(Wire.encodeWatch(seq: 0x0A0B_0C0D), bytes(Self.watch))
    }

    func testLogMatchesFirmware() throws {
        let records = try Wire.decodeLog(bytes(Self.logPacket))
        XCTAssertEqual(records.count, 1)
        let r = records[0]
        XCTAssertEqual(r.seq, 0x0102_0304)
        XCTAssertEqual(r.cycleStartUs, 0x0506_0708)
        XCTAssertEqual(r.droppedTotal, 9)
        XCTAssertEqual(r.wakeLatencyUs, 10)
        XCTAssertEqual(r.procUs, 11)
        XCTAssertEqual(r.policyUs, 12)
        XCTAssertEqual(r.batteryMv, 3700)
        XCTAssertEqual(r.int1Missed, 13)
        XCTAssertEqual(r.fifoWords, 14)
        XCTAssertEqual(r.state, 3)
        XCTAssertEqual(r.activeController, 1)
        XCTAssertEqual(r.flags, 0x11)
        XCTAssertEqual(r.attitude[0], 0.1)
        XCTAssertEqual(r.attitude[1], 0.2)
        XCTAssertEqual(r.duty[3], Float(0.1 * 18))
        // 読んだものを詰め直すと、同じバイト列に戻る
        XCTAssertEqual(Wire.encodeLog(records), bytes(Self.logPacket))
    }
}
