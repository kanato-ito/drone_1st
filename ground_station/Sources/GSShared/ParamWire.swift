import Foundation

/// 設定 TCP（機体の 47003）の形式。正本はリポジトリの docs/step4_comm.md 3章。
///
/// - フレーム：長さ u16（この後ろのバイト数）＋本体。リトルエンディアン、CRC なし。返信も同じフレーム
/// - 要求の本体：SET_PARAM 12B（type, 予備, param_id u16, request_id u32, value f32）、GET_PARAM 8B（type, 予備, param_id, request_id）
/// - 返信の本体 12B：type 0x80, result u8, param_id u16, request_id u32, value f32（処理後の機体の今の値）
/// - 変更（SET）は機体が飛行指示待機のときだけ受け付ける。読み出し（GET）はいつでも
public enum ParamWire {
    public static let port: UInt16 = 47003
    public static let replyType: UInt8 = 0x80
    public static let replyBodySize = 12
    /// これを超える長さのフレームは不正（機体は接続を閉じる）
    public static let maxBodySize = 512
    /// 方策の重みの断片 1 つに入る float の数（機体の CMD_CHUNK_FLOATS）
    public static let chunkFloats = 48

    /// 要求の種類（機体の cmd_type_t と同じ番号）
    public enum CommandType: UInt8, Sendable {
        case setParam = 1
        case selectController = 2
        case policyChunk = 3
        case policyCommit = 4
        case getParam = 5
    }

    /// 返信の result（機体の cmd_result_t と同じ番号）
    public enum Result: UInt8, Codable, Sendable {
        case accepted = 0
        /// 飛行指示待機でない
        case rejectedState = 1
        /// 範囲外・未知の ID・整数でない など
        case rejectedInvalid = 2
        case rejectedBusy = 3
    }

    public static func resultText(_ code: UInt8) -> String {
        switch Result(rawValue: code) {
        case .accepted: return "受け付けました"
        case .rejectedState: return "拒否：飛行指示待機ではありません"
        case .rejectedInvalid: return "拒否：範囲外か、条件に合いません"
        case .rejectedBusy: return "拒否：機体が忙しい"
        case nil: return "不明な返事（\(code)）"
        }
    }

    public struct Reply: Equatable, Sendable {
        public var result: UInt8
        public var paramID: UInt16
        public var requestID: UInt32
        public var value: Float

        public init(result: UInt8, paramID: UInt16, requestID: UInt32, value: Float) {
            self.result = result
            self.paramID = paramID
            self.requestID = requestID
            self.value = value
        }
    }

    /// 機体が受ける要求（にせの機体と試験で使う）
    public enum Command: Equatable, Sendable {
        case set(paramID: UInt16, requestID: UInt32, value: Float)
        case get(paramID: UInt16, requestID: UInt32)
        /// 制御器の切り替え・方策の重み（まだ使わない。種類と request_id だけ読む）
        case other(type: UInt8, requestID: UInt32)
    }

    public enum Parsed<T: Equatable>: Equatable {
        /// まだ 1 フレーム分そろっていない
        case needMore
        /// 1 フレーム取り出せた。`consumed` バイト（長さの 2B を含む）を使った
        case frame(T, consumed: Int)
        /// 不正。接続を閉じる
        case bad
    }

    // MARK: - 詰める

    public static func encodeSet(requestID: UInt32, paramID: UInt16, value: Float) -> Data {
        var w = ByteWriter()
        w.u8(CommandType.setParam.rawValue)
        w.u8(0)
        w.u16(paramID)
        w.u32(requestID)
        w.f32(value)
        return frame(w.bytes)
    }

    public static func encodeGet(requestID: UInt32, paramID: UInt16) -> Data {
        var w = ByteWriter()
        w.u8(CommandType.getParam.rawValue)
        w.u8(0)
        w.u16(paramID)
        w.u32(requestID)
        return frame(w.bytes)
    }

    public static func encodeReply(_ r: Reply) -> Data {
        var w = ByteWriter()
        w.u8(replyType)
        w.u8(r.result)
        w.u16(r.paramID)
        w.u32(r.requestID)
        w.f32(r.value)
        return frame(w.bytes)
    }

    private static func frame(_ body: [UInt8]) -> Data {
        var w = ByteWriter()
        w.u16(UInt16(body.count))
        return Data(w.bytes + body)
    }

    // MARK: - 読む

    /// 受信バッファの先頭から返信を 1 つ取り出す。
    public static func parseReply(_ b: [UInt8]) -> Parsed<Reply> {
        guard b.count >= 2 else { return .needMore }
        let len = Int(le16(b, 0))
        guard len == replyBodySize else { return .bad }
        if b.count >= 3, b[2] != replyType { return .bad }
        guard b.count >= 2 + len else { return .needMore }
        let r = Reply(result: b[3], paramID: le16(b, 4), requestID: le32(b, 6), value: Float(bitPattern: le32(b, 10)))
        return .frame(r, consumed: 2 + len)
    }

    /// 受信バッファの先頭から要求を 1 つ取り出す（機体の comm_tcp_parse_frame と同じ判断）。
    public static func parseCommand(_ b: [UInt8]) -> Parsed<Command> {
        guard b.count >= 2 else { return .needMore }
        let len = Int(le16(b, 0))
        guard len > 0, len <= maxBodySize else { return .bad }
        guard b.count >= 3 else { return .needMore }
        guard let type = CommandType(rawValue: b[2]) else { return .bad }
        let expected: Int
        switch type {
        case .setParam, .selectController: expected = 12
        case .policyCommit: expected = 16
        case .getParam: expected = 8
        case .policyChunk:
            guard b.count >= 6 else { return .needMore }
            let count = Int(le16(b, 4))
            guard (1...chunkFloats).contains(count) else { return .bad }
            expected = 12 + 4 * count
        }
        guard len == expected else { return .bad }
        guard b.count >= 2 + len else { return .needMore }
        let requestID = le32(b, 6)
        let command: Command
        switch type {
        case .setParam:
            command = .set(paramID: le16(b, 4), requestID: requestID, value: Float(bitPattern: le32(b, 10)))
        case .getParam:
            command = .get(paramID: le16(b, 4), requestID: requestID)
        default:
            command = .other(type: type.rawValue, requestID: requestID)
        }
        return .frame(command, consumed: 2 + len)
    }

    private static func le16(_ b: [UInt8], _ i: Int) -> UInt16 {
        UInt16(b[i]) | (UInt16(b[i + 1]) << 8)
    }

    private static func le32(_ b: [UInt8], _ i: Int) -> UInt32 {
        (0..<4).reduce(UInt32(0)) { $0 | (UInt32(b[i + $1]) << (8 * UInt32($1))) }
    }
}
