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

    public init() {}
}

/// 画面 → 通信係：指示。
public enum LinkRequest: Codable, Sendable, Equatable {
    /// 通信係を終わらせる（画面を閉じたとき）
    case shutdown
    /// 非常停止の旗を下ろす
    case clearEstop
}

public enum LinkCoding {
    public static func encode<T: Encodable>(_ value: T) -> Data? {
        try? JSONEncoder().encode(value)
    }

    public static func decode<T: Decodable>(_ type: T.Type, from data: Data) -> T? {
        try? JSONDecoder().decode(type, from: data)
    }
}
