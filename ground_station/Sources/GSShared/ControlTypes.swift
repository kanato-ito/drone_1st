import Foundation

/// 画面と通信係の間の通信（Mac の中だけ、127.0.0.1 の UDP）で使うポート。
public enum LinkPorts {
    /// 画面 → 通信係（終了の指示など）。通信係がこのポートを持つ。
    /// 2つ目の通信係はここを取れずに終わるので、通信係は常に1つだけになる。
    public static let helperCommand: UInt16 = 47101
    /// 通信係 → 画面（状態の知らせ）。画面がこのポートを持つ。
    public static let uiStatus: UInt16 = 47102
}

/// 操縦パケットを送る頻度（設計メモ6章：50Hz）。
public enum ControlTiming {
    public static let sendHz: Double = 50
    public static var sendInterval: Double { 1.0 / sendHz }
}

/// 操縦パケットの旗。ファームの CTRL_FLAG_*（firmware/include/control_packet.h）と同じビット。
public struct ControlFlags: OptionSet, Codable, Sendable, Hashable {
    public let rawValue: UInt32
    public init(rawValue: UInt32) { self.rawValue = rawValue }

    /// アーム要求。ボタンを押している間ずっと立てる（機体は 0→1 の変化を見る）。
    public static let armRequest = ControlFlags(rawValue: 1 << 0)
    /// ディスアーム。
    public static let disarm = ControlFlags(rawValue: 1 << 1)
    /// 非常停止。
    public static let estop = ControlFlags(rawValue: 1 << 2)
    /// 人の指示で PID に取り上げさせる。
    public static let takeoverPID = ControlFlags(rawValue: 1 << 3)
}

/// コントローラーのその瞬間の値。スティックは -1...1（上・右が +）。
/// GameController に依存しない形にして、操縦の計算を試験できるようにしている。
public struct GamepadSnapshot: Codable, Sendable, Equatable {
    public var leftX: Float = 0
    public var leftY: Float = 0
    public var rightX: Float = 0
    public var rightY: Float = 0
    public var buttonA = false
    public var buttonB = false
    public var buttonX = false
    public var buttonY = false
    public var leftShoulder = false

    // ここから下は画面の操作だけに使う（console の pad_input）。操縦の計算（Pilot）では見ない。
    public var rightShoulder = false
    public var dpadUp = false
    public var dpadDown = false
    public var dpadLeft = false
    public var dpadRight = false
    /// トリガーの引き具合。0...1
    public var leftTrigger: Float = 0
    public var rightTrigger: Float = 0

    public init() {}
}

/// 機体へ送る操縦の指令（ファームの control_packet_t の中身。通し番号は送るときに付ける）。
public struct ControlCommand: Codable, Sendable, Equatable {
    /// 目標ロール [rad]
    public var roll: Float = 0
    /// 目標ピッチ [rad]
    public var pitch: Float = 0
    /// 目標ヨー角 [rad]、-π...π
    public var yaw: Float = 0
    /// スロットル 0...1
    public var throttle: Float = 0
    public var flags: ControlFlags = []

    public init() {}
}
