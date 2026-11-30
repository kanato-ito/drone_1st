import XCTest
@testable import GSShared

final class WireFormatTests: XCTestCase {
    func testCRC32MatchesZlib() {
        // zlib.crc32(b"123456789") == 0xCBF43926（CRC-32 の標準の検査値）
        XCTAssertEqual(CRC32.checksum(Array("123456789".utf8)), 0xCBF4_3926)
        XCTAssertEqual(CRC32.checksum([UInt8]()), 0)
    }

    func testControlPacketLayout() throws {
        var c = ControlCommand()
        c.roll = 0.1
        c.pitch = -0.2
        c.yaw = 3.0
        c.throttle = 0.5
        c.flags = [.armRequest, .estop]
        let data = Wire.encodeControl(seq: 0x0102_0304, c)
        let b = [UInt8](data)
        XCTAssertEqual(b.count, 32)
        XCTAssertEqual(Array(b[0..<4]), [0x44, 0x31, 1, 1])
        XCTAssertEqual(Array(b[4..<8]), [0x04, 0x03, 0x02, 0x01], "リトルエンディアン")
        XCTAssertEqual(Array(b[20..<24]), [0x00, 0x00, 0x00, 0x3F], "0.5 = 0x3F000000")
        XCTAssertEqual(Array(b[24..<28]), [0x05, 0, 0, 0], "旗 1|4")
        let crc = CRC32.checksum(b[0..<28])
        XCTAssertEqual(Array(b[28..<32]), [UInt8(crc & 0xFF), UInt8((crc >> 8) & 0xFF), UInt8((crc >> 16) & 0xFF), UInt8(crc >> 24)])

        let (seq, back) = try Wire.decodeControl(data)
        XCTAssertEqual(seq, 0x0102_0304)
        XCTAssertEqual(back, c)
    }

    func testWatchPacket() {
        let b = [UInt8](Wire.encodeWatch(seq: 7))
        XCTAssertEqual(b.count, 12)
        XCTAssertEqual(Array(b[0..<8]), [0x44, 0x31, 1, 3, 7, 0, 0, 0])
        XCTAssertEqual(Wire.peekKind(Data(b)), 3)
    }

    func testLogRoundTripAndSize() throws {
        let records: [LogRecord] = (0..<8).map { i in
            var r = LogRecord()
            r.seq = UInt32(100 + i)
            r.cycleStartUs = 0xFFFF_FF00 &+ UInt32(i)
            r.batteryMv = 3987
            r.state = 3
            r.estopReason = 9
            r.flags = LogFlags.motorsOn.union(.mixerSaturated).rawValue
            r.attitude = [0.01, -0.02, Float(i)]
            r.duty = [0.1, 0.2, 0.3, 0.6]
            r.targetThrust = 12.5
            return r
        }
        let data = Wire.encodeLog(records)
        XCTAssertEqual(data.count, 828)
        XCTAssertEqual(Wire.logRecordSize, 102)
        XCTAssertEqual(try Wire.decodeLog(data), records)
    }

    func testLogRecordFieldOffsets() throws {
        var r = LogRecord()
        r.seq = 1
        r.batteryMv = 0x0ABC // オフセット 18（u32×3 + u16×3）
        r.state = 0x55       // オフセット 23（u16×5 の後の fifo_words の次）
        r.attitude = [1, 0, 0] // オフセット 30
        r.duty = [0, 0, 0, 2] // 最後の 4 バイト（オフセット 98）
        let b = [UInt8](Wire.encodeLog([r]))
        let rec = Array(b[8..<(8 + 102)])
        XCTAssertEqual(Array(rec[18..<20]), [0xBC, 0x0A])
        XCTAssertEqual(rec[23], 0x55)
        XCTAssertEqual(Array(rec[30..<34]), [0x00, 0x00, 0x80, 0x3F], "1.0f")
        XCTAssertEqual(Array(rec[98..<102]), [0x00, 0x00, 0x00, 0x40], "2.0f")
    }

    func testRejectsBrokenPackets() {
        var r = LogRecord()
        r.seq = 1
        var b = [UInt8](Wire.encodeLog([r]))
        b[20] ^= 0x01
        XCTAssertThrowsError(try Wire.decodeLog(Data(b))) { XCTAssertEqual($0 as? Wire.DecodeError, .badCRC) }

        var v = [UInt8](Wire.encodeLog([r]))
        v[2] = 2
        XCTAssertThrowsError(try Wire.decodeLog(Data(v))) { XCTAssertEqual($0 as? Wire.DecodeError, .badVersion(2)) }

        let control = Wire.encodeControl(seq: 1, ControlCommand())
        XCTAssertThrowsError(try Wire.decodeLog(control)) { XCTAssertEqual($0 as? Wire.DecodeError, .wrongKind(1)) }

        XCTAssertThrowsError(try Wire.decodeLog(Data([0x44, 0x31]))) { XCTAssertEqual($0 as? Wire.DecodeError, .tooShort) }
    }

    func testStateTexts() {
        XCTAssertEqual(DroneText.state(5), "非常停止")
        XCTAssertEqual(DroneText.estopReason(9), "IMU設定の不一致")
        XCTAssertEqual(DroneText.state(42), "不明(42)")
    }
}
