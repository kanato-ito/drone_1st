import Foundation

/// 操縦の割り当てと感度。ボタンの割り当ては設計メモ3章の表（非常停止とスロットルは決定、ほかは案）。
public struct PilotConfig: Sendable, Equatable {
    /// スティックの遊び。これより小さい倒し方は 0 とみなす。
    public var stickDeadzone: Float = 0.10
    /// スロットルが増減する速さ [1/秒]。0.25 なら、いっぱいに倒して 4 秒で 0→1。
    public var throttleRatePerSecond: Float = 0.25
    /// 右スティックをいっぱいに倒したときの目標の傾き [rad]。ファームは ±30° で切る。
    public var maxTiltRadians: Float = 15 * .pi / 180
    /// 左スティックをいっぱいに倒したときの目標ヨーの変わる速さ [rad/秒]。
    public var yawRateRadiansPerSecond: Float = 90 * .pi / 180

    public init() {}
}

/// ゲームパッドの値から操縦の指令を作る。通信係の 50Hz の周期ごとに `step` を呼ぶ。
///
/// - スロットル（案C、決定）：左スティックの上下で増減し、離すとその値を保つ。起動時は 0。
///   LB を押している間は 0（モーターが止まる。地上・試験台用）。
/// - 非常停止（決定）：B を 1 回押すと立ち、`clearEstop()` を呼ぶまで立て続ける。
///   機体は電源の入れ直しでしか非常停止から戻らないので、取りこぼしなく届けるため。
/// - アーム要求 A、ディスアーム X、PID への取り上げ Y は、押している間だけ立てる（案）。
///   ディスアームと非常停止は、アーム要求より優先する。
/// - 目標の傾きとヨーの向き（符号）は、ステップ4で試験台に載せて確かめる。
public struct Pilot: Sendable {
    public var config: PilotConfig
    public private(set) var throttle: Float = 0
    public private(set) var yaw: Float = 0
    public private(set) var estopLatched = false

    public init(config: PilotConfig = PilotConfig()) {
        self.config = config
    }

    /// 1周期ぶん進めて、送る指令を返す。`dt` は前の周期からの秒数。
    public mutating func step(_ pad: GamepadSnapshot, dt: Float) -> ControlCommand {
        let dt = max(0, min(dt, 0.1)) // 止まっていた後に一気に変わらないように

        if pad.buttonB {
            estopLatched = true
        }

        if pad.leftShoulder {
            throttle = 0
        } else {
            let lift = applyDeadzone(pad.leftY)
            throttle = clamp(throttle + lift * config.throttleRatePerSecond * dt, 0, 1)
        }

        // 右に倒す → 機体から見て右回り（ヨー角は z 上向きの反時計回りが + なので減らす）
        let yawInput = applyDeadzone(pad.leftX)
        yaw = wrapAngle(yaw - yawInput * config.yawRateRadiansPerSecond * dt)

        var command = ControlCommand()
        command.roll = applyDeadzone(pad.rightX) * config.maxTiltRadians
        command.pitch = applyDeadzone(pad.rightY) * config.maxTiltRadians
        command.yaw = yaw
        command.throttle = throttle

        var flags: ControlFlags = []
        if estopLatched { flags.insert(.estop) }
        if pad.buttonX { flags.insert(.disarm) }
        if pad.buttonY { flags.insert(.takeoverPID) }
        if pad.buttonA && !flags.contains(.disarm) && !flags.contains(.estop) {
            flags.insert(.armRequest)
        }
        command.flags = flags
        return command
    }

    /// コントローラーが切れたとき。スロットルを 0 に戻す（つなぎ直した瞬間に回り出さないように）。
    /// 非常停止は解かない。
    public mutating func resetForDisconnect() {
        throttle = 0
    }

    /// 非常停止を下ろす。機体の電源を入れ直したあと、画面の操作で呼ぶ想定。
    public mutating func clearEstop() {
        estopLatched = false
    }

    func applyDeadzone(_ value: Float) -> Float {
        let v = clamp(value, -1, 1)
        let dz = config.stickDeadzone
        guard abs(v) > dz else { return 0 }
        let scaled = (abs(v) - dz) / (1 - dz)
        return v < 0 ? -scaled : scaled
    }
}

func clamp(_ value: Float, _ lower: Float, _ upper: Float) -> Float {
    min(max(value, lower), upper)
}

/// 角度を -π...π に折り返す。
func wrapAngle(_ angle: Float) -> Float {
    var a = angle.truncatingRemainder(dividingBy: 2 * .pi)
    if a > .pi { a -= 2 * .pi }
    if a < -.pi { a += 2 * .pi }
    return a
}
