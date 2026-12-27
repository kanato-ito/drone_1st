/// A ボタンを、操縦（アーム）と画面（決定）の、どちらか一方だけに渡す。
///
/// STANDBY で A を押すとアームなので、画面の「決定」と重ねない。振り分けるのは A だけで、
/// B（非常停止）・X（ディスアーム）・ほかの操縦は、画面が何をしていても必ず操縦に渡る。
/// 時計にもコントローラーにも触らない（今の時刻は引数で渡す。単位は秒）。
public struct AButtonRouter: Sendable {
    /// 画面からの指示（0.1 秒ごと）がこれだけ途切れたら、操縦に戻す
    public static let timeout = 0.3

    /// 最後に「画面で使う」と言われた時刻。使わないなら nil
    private var requestedAt: Double?
    private var wasPressed = false
    private var wasForScreen = false
    /// 押したまま渡し先が変わった。一度離すまで、どちらにも渡さない
    private var waitsForRelease = false

    public init() {}

    /// 画面からの指示。
    public mutating func request(_ on: Bool, now: Double) {
        requestedAt = on ? now : nil
    }

    /// 1周期ぶん。`pressed` は A が押されているか。
    public mutating func route(pressed: Bool, now: Double) -> (pilot: Bool, screen: Bool) {
        let forScreen = requestedAt.map { now - $0 < Self.timeout } ?? false
        if forScreen != wasForScreen && wasPressed { waitsForRelease = true }
        if !pressed { waitsForRelease = false }
        wasForScreen = forScreen
        wasPressed = pressed
        let active = pressed && !waitsForRelease
        return (pilot: active && !forScreen, screen: active && forScreen)
    }
}
