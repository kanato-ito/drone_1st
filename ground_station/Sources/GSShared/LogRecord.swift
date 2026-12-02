import Foundation

/// 機体の飛行ログ1周期ぶん（firmware/include/log_record.h の log_record_t と同じ項目・同じ順）。
/// 線の上では 102 バイト（すき間なし）。
public struct LogRecord: Codable, Sendable, Equatable {
    public var seq: UInt32 = 0
    public var cycleStartUs: UInt32 = 0
    public var droppedTotal: UInt32 = 0
    public var wakeLatencyUs: UInt16 = 0
    public var procUs: UInt16 = 0
    public var policyUs: UInt16 = 0
    public var batteryMv: UInt16 = 0
    public var int1Missed: UInt16 = 0
    public var fifoWords: UInt8 = 0
    public var state: UInt8 = 0
    public var estopReason: UInt8 = 0
    public var descentReason: UInt8 = 0
    public var activeController: UInt8 = 0
    public var takeoverReason: UInt8 = 0
    public var flags: UInt8 = 0
    public var reserved: UInt8 = 0
    /// roll, pitch, yaw [rad]
    public var attitude: [Float] = [0, 0, 0]
    /// [rad/s]
    public var rate: [Float] = [0, 0, 0]
    public var targetAttitude: [Float] = [0, 0, 0]
    public var targetThrust: Float = 0
    /// 推力、トルク3
    public var output: [Float] = [0, 0, 0, 0]
    /// M1..M4
    public var duty: [Float] = [0, 0, 0, 0]

    public init() {}

    init(reading r: inout ByteReader) {
        seq = r.u32()
        cycleStartUs = r.u32()
        droppedTotal = r.u32()
        wakeLatencyUs = r.u16()
        procUs = r.u16()
        policyUs = r.u16()
        batteryMv = r.u16()
        int1Missed = r.u16()
        fifoWords = r.u8()
        state = r.u8()
        estopReason = r.u8()
        descentReason = r.u8()
        activeController = r.u8()
        takeoverReason = r.u8()
        flags = r.u8()
        reserved = r.u8()
        attitude = (0..<3).map { _ in r.f32() }
        rate = (0..<3).map { _ in r.f32() }
        targetAttitude = (0..<3).map { _ in r.f32() }
        targetThrust = r.f32()
        output = (0..<4).map { _ in r.f32() }
        duty = (0..<4).map { _ in r.f32() }
    }

    func write(to w: inout ByteWriter) {
        w.u32(seq)
        w.u32(cycleStartUs)
        w.u32(droppedTotal)
        w.u16(wakeLatencyUs)
        w.u16(procUs)
        w.u16(policyUs)
        w.u16(batteryMv)
        w.u16(int1Missed)
        w.u8(fifoWords)
        w.u8(state)
        w.u8(estopReason)
        w.u8(descentReason)
        w.u8(activeController)
        w.u8(takeoverReason)
        w.u8(flags)
        w.u8(reserved)
        for v in fixed(attitude, 3) + fixed(rate, 3) + fixed(targetAttitude, 3) { w.f32(v) }
        w.f32(targetThrust)
        for v in fixed(output, 4) + fixed(duty, 4) { w.f32(v) }
    }

    private func fixed(_ a: [Float], _ n: Int) -> [Float] {
        Array((a + Array(repeating: 0, count: n)).prefix(n))
    }
}

/// LOG_FLAG_*（log_record.h）
public struct LogFlags: OptionSet, Sendable {
    public let rawValue: UInt8
    public init(rawValue: UInt8) { self.rawValue = rawValue }
    public static let motorsOn = LogFlags(rawValue: 1 << 0)
    public static let mixerSaturated = LogFlags(rawValue: 1 << 1)
    public static let fifoOverrun = LogFlags(rawValue: 1 << 2)
    public static let fifoTruncated = LogFlags(rawValue: 1 << 3)
    public static let policyActive = LogFlags(rawValue: 1 << 4)
}

/// ログの数値を画面用の言葉にする（flight_state.h、guard.h、controller.h の enum と同じ順）。
public enum DroneText {
    public static func state(_ v: UInt8) -> String {
        ["起動・初期化", "通信待機", "飛行指示待機", "飛行", "非常時降下", "非常停止"][safe: v] ?? "不明(\(v))"
    }

    public static func estopReason(_ v: UInt8) -> String {
        ["なし", "起動時にIMU無応答", "ウォッチドッグ再起動", "IMU途絶", "傾きが大きすぎる",
         "操縦者の非常停止", "降下して着地", "降下の時間切れ", "内部エラー", "IMU設定の不一致"][safe: v] ?? "不明(\(v))"
    }

    public static func descentReason(_ v: UInt8) -> String {
        ["なし", "通信途絶", "電池低下"][safe: v] ?? "不明(\(v))"
    }

    public static func takeoverReason(_ v: UInt8) -> String {
        ["なし", "傾き", "角速度", "方策の出力が異常", "方策の出力が張りつき", "方策の計算超過", "人の指示"][safe: v] ?? "不明(\(v))"
    }

    public static func controller(_ v: UInt8) -> String {
        ["PID", "方策"][safe: v] ?? "不明(\(v))"
    }
}

extension Array {
    subscript(safe i: UInt8) -> Element? {
        Int(i) < count ? self[Int(i)] : nil
    }
}
