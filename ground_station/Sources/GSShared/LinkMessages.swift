import Foundation

/// 通信係 → 画面：その周期の状態。50Hz で送る。
public struct LinkStatus: Codable, Sendable, Equatable {
    /// 通信係の中の通し番号（画面が抜けを数える用）
    public var seq: UInt32 = 0
    /// 通信係が起動してからの秒数
    public var uptime: Double = 0
    public var controllerConnected = false
    public var controllerName: String?
    /// コントローラーが切れた回数（起動してから）
    public var controllerDisconnects: UInt32 = 0
    public var pad = GamepadSnapshot()
    /// 機体へ送る指令。コントローラーが切れている間は nil（送らない）
    public var command: ControlCommand?
    public var estopLatched = false
    /// 50Hz の周期が予定からどれだけ遅れたか（直近の最大）[ms]
    public var maxTickLateMs: Double = 0
    /// 機体とのやり取り
    public var drone = DroneLinkStatus()
    /// 記録しているファイル（作れなかったら nil）
    public var logFile: String?

    public init() {}
}

/// 機体とのやり取りの様子（通信係が数える）。
public struct DroneLinkStatus: Codable, Sendable, Equatable {
    /// 送り先の機体の IP（未設定なら nil）
    public var host: String?
    /// いま送っているもの
    public var sending: Sending = .nothing
    /// 機体へ送った操縦パケットの数
    public var controlSent: UInt64 = 0
    /// 正しく受け取ったログパケットの数
    public var logPackets: UInt64 = 0
    /// 受け取ったレコードの数
    public var records: UInt64 = 0
    /// 目印・版・CRC・長さが合わずに捨てたパケットの数
    public var badPackets: UInt64 = 0
    /// レコードの通し番号の飛びから数えた、届かなかったレコードの数（Wi-Fi で落ちた分と機体が捨てた分の合計）
    public var missingRecords: UInt64 = 0
    /// 最後にログを受け取ってからの時間 [秒]（受け取っていなければ nil）
    public var lastLogAge: Double?
    /// 最後に受け取ったレコード
    public var latest: LogRecord?

    public enum Sending: String, Codable, Sendable {
        case nothing
        case control
        case watch
    }

    public init() {}
}

/// 画面 → 通信係：指示。
public enum LinkRequest: Codable, Sendable, Equatable {
    /// 通信係を終わらせる（画面を閉じたとき）
    case shutdown
    /// 非常停止の旗を下ろす
    case clearEstop
    /// 機体の IP を設定する（空文字なら送らない）
    case setDroneHost(String)
}

public enum LinkCoding {
    public static func encode<T: Encodable>(_ value: T) -> Data? {
        try? JSONEncoder().encode(value)
    }

    public static func decode<T: Decodable>(_ type: T.Type, from data: Data) -> T? {
        try? JSONDecoder().decode(type, from: data)
    }
}
