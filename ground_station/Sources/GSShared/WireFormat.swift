import Foundation

/// 機体との UDP の形式（ステップ④のスレッドで決定、2026-11-30 kanato 承認）。
///
/// - リトルエンディアン。構造体はそのまま送らず、項目を順にすき間なく詰める
/// - 先頭4バイト：目印 0x44 0x31（"D1"）・版・種類
/// - 末尾：CRC-32（IEEE。zlib.crc32 と同じ）。範囲は先頭から CRC の手前まで
/// - ポート：機体が受ける操縦 47001、Mac が受けるログ 47002。
///   機体はログを「最後に操縦（または見ているだけ）を送ってきた相手の IP:47002」へ送る
public enum Wire {
    public static let magic: [UInt8] = [0x44, 0x31]
    public static let version: UInt8 = 1
    public static let dronePort: UInt16 = 47001
    public static let logPort: UInt16 = 47002

    public enum Kind: UInt8, Sendable {
        case control = 1
        case log = 2
        /// 見ているだけ：操縦を送っていない間に、ログの送り先を知らせるためだけに送る。
        /// 機体は通信途絶の判定に数えない
        case watch = 3
    }

    public static let controlSize = 32
    public static let watchSize = 12
    public static let logRecordSize = 102
    public static let maxRecordsPerLog = 8

    public enum DecodeError: Error, Equatable, Sendable {
        case tooShort
        case badMagic
        case badVersion(UInt8)
        case wrongKind(UInt8)
        case badCRC
        case badLength
    }

    // MARK: 操縦

    public static func encodeControl(seq: UInt32, _ c: ControlCommand) -> Data {
        var w = ByteWriter()
        w.header(.control)
        w.u32(seq)
        w.f32(c.roll)
        w.f32(c.pitch)
        w.f32(c.yaw)
        w.f32(c.throttle)
        w.u32(c.flags.rawValue)
        return w.finishWithCRC()
    }

    public static func decodeControl(_ data: Data) throws -> (seq: UInt32, command: ControlCommand) {
        var r = try ByteReader(checking: data, kind: .control)
        guard data.count == controlSize else { throw DecodeError.badLength }
        let seq = r.u32()
        var c = ControlCommand()
        c.roll = r.f32()
        c.pitch = r.f32()
        c.yaw = r.f32()
        c.throttle = r.f32()
        c.flags = ControlFlags(rawValue: r.u32())
        return (seq, c)
    }

    // MARK: 見ているだけ

    public static func encodeWatch(seq: UInt32) -> Data {
        var w = ByteWriter()
        w.header(.watch)
        w.u32(seq)
        return w.finishWithCRC()
    }

    /// 先頭の種類だけを見る（CRC は確かめない）。受け取り側の振り分け用。
    public static func peekKind(_ data: Data) -> UInt8? {
        guard data.count >= 4 else { return nil }
        let b = [UInt8](data.prefix(4))
        guard b[0] == magic[0], b[1] == magic[1] else { return nil }
        return b[3]
    }

    // MARK: ログ

    public static func encodeLog(_ records: [LogRecord]) -> Data {
        precondition((1...maxRecordsPerLog).contains(records.count))
        var w = ByteWriter()
        w.header(.log)
        w.u8(UInt8(records.count))
        w.u8(0); w.u8(0); w.u8(0)
        for rec in records { rec.write(to: &w) }
        return w.finishWithCRC()
    }

    public static func decodeLog(_ data: Data) throws -> [LogRecord] {
        var r = try ByteReader(checking: data, kind: .log)
        guard data.count >= 8 + 4 else { throw DecodeError.badLength }
        let count = Int(r.u8())
        r.skip(3)
        guard (1...maxRecordsPerLog).contains(count),
              data.count == 8 + count * logRecordSize + 4 else { throw DecodeError.badLength }
        return (0..<count).map { _ in LogRecord(reading: &r) }
    }
}

// MARK: - CRC-32（IEEE 802.3、反転多項式 0xEDB88320、初期値・最後の XOR 0xFFFFFFFF）

public enum CRC32 {
    private static let table: [UInt32] = (0..<256).map { i -> UInt32 in
        var c = UInt32(i)
        for _ in 0..<8 { c = (c & 1) != 0 ? (0xEDB8_8320 ^ (c >> 1)) : (c >> 1) }
        return c
    }

    public static func checksum<S: Sequence>(_ bytes: S) -> UInt32 where S.Element == UInt8 {
        var crc: UInt32 = 0xFFFF_FFFF
        for b in bytes { crc = table[Int((crc ^ UInt32(b)) & 0xFF)] ^ (crc >> 8) }
        return crc ^ 0xFFFF_FFFF
    }
}

// MARK: - 詰める・読む

public struct ByteWriter {
    public private(set) var bytes: [UInt8] = []
    public init() {}

    mutating func header(_ kind: Wire.Kind) {
        bytes += Wire.magic
        bytes.append(Wire.version)
        bytes.append(kind.rawValue)
    }

    public mutating func u8(_ v: UInt8) { bytes.append(v) }
    public mutating func u16(_ v: UInt16) { withUnsafeBytes(of: v.littleEndian) { bytes += $0 } }
    public mutating func u32(_ v: UInt32) { withUnsafeBytes(of: v.littleEndian) { bytes += $0 } }
    public mutating func f32(_ v: Float) { u32(v.bitPattern) }

    mutating func finishWithCRC() -> Data {
        u32(CRC32.checksum(bytes))
        return Data(bytes)
    }
}

public struct ByteReader {
    private let bytes: [UInt8]
    private var index = 0

    /// 目印・版・種類・CRC を確かめ、ヘッダの直後から読めるようにする。
    init(checking data: Data, kind: Wire.Kind) throws {
        let b = [UInt8](data)
        guard b.count >= 8 else { throw Wire.DecodeError.tooShort }
        guard b[0] == Wire.magic[0], b[1] == Wire.magic[1] else { throw Wire.DecodeError.badMagic }
        guard b[2] == Wire.version else { throw Wire.DecodeError.badVersion(b[2]) }
        guard b[3] == kind.rawValue else { throw Wire.DecodeError.wrongKind(b[3]) }
        let body = b[0..<(b.count - 4)]
        let tail = b[(b.count - 4)...]
        let stored = tail.enumerated().reduce(UInt32(0)) { $0 | (UInt32($1.element) << (8 * UInt32($1.offset))) }
        guard CRC32.checksum(body) == stored else { throw Wire.DecodeError.badCRC }
        bytes = b
        index = 4
    }

    mutating func skip(_ n: Int) { index += n }

    public mutating func u8() -> UInt8 {
        defer { index += 1 }
        return bytes[index]
    }

    public mutating func u16() -> UInt16 {
        defer { index += 2 }
        return UInt16(bytes[index]) | (UInt16(bytes[index + 1]) << 8)
    }

    public mutating func u32() -> UInt32 {
        defer { index += 4 }
        return (0..<4).reduce(UInt32(0)) { $0 | (UInt32(bytes[index + $1]) << (8 * UInt32($1))) }
    }

    public mutating func f32() -> Float { Float(bitPattern: u32()) }
}
