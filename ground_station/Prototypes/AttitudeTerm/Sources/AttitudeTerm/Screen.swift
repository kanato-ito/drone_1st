import Foundation

/// 文字の部分（ls-horizons 風：大きなロゴ、数字キーの見出し、枠なし、桃色の見出し）。
@MainActor
enum Screen {
    private static let logo = [
        "█▀▄ █▀▄ █▀█ █▄ █ █▀▀",
        "█ █ █▀▄ █ █ █ ▀█ █▀▀",
        "▀▀  ▀ ▀ ▀▀▀ ▀  ▀ ▀▀▀",
    ]

    static func text(
        _ a: FakeAttitude, options: Options, stats: Stats, pixels: Int,
        panelLeft x: Int, top: Int, bottom: Int, elapsed: Double, paused: Bool
    ) -> String {
        var s = ""
        func line(_ row: Int, _ column: Int, _ text: String) {
            guard row < bottom else { return }
            s += "\u{1b}[\(row);\(column)H\(text)\u{1b}[0m\u{1b}[K"
        }
        for (i, l) in logo.enumerated() { line(2 + i, 3, gradient(l)) }
        line(5, 3, dim("Instruments in the terminal · prototype · dummy data"))
        line(7, 3, "\u{1b}[1;38;5;135m▶ [1] Flight\u{1b}[0m   " + dim("[2] Params   [3] Settings"))
        line(9, 3, heading("Attitude"))

        let d = 180 / Float.pi
        line(top, x, heading("Angle"))
        line(top + 1, x, label("roll ") + value(String(format: "%+6.1f°", a.roll * d)) + target(a.targetRoll * d))
        line(top + 2, x, label("pitch") + value(String(format: "%+6.1f°", a.pitch * d)) + target(a.targetPitch * d))

        line(top + 3, x, label("yaw  ") + value(String(format: "%+6.1f°", a.yaw * d)) + target(a.targetYaw * d))

        line(top + 5, x, heading("Motors") + dim("  (dummy)"))
        for i in 0..<4 {
            let side: Float = i < 2 ? 1 : -1
            let duty = 0.30 + 0.12 * side * a.roll + 0.10 * (i % 2 == 0 ? 1 : -1) * a.pitch
            line(top + 6 + i, x, label("M\(i + 1)") + " " + bar(duty / 0.6) + value(String(format: " %.2f", duty)))
        }

        line(top + 11, x, heading("Measure") + dim("  \(options.medium.rawValue)  \(pixels)x\(Int((Double(pixels) * InstrumentPanel.size.height / InstrumentPanel.size.width).rounded())) px"))
        line(top + 12, x, label("fps   ") + value(String(format: "%5.1f", elapsed > 0 ? Double(stats.frames) / elapsed : 0)) + dim(" / \(options.fps)"))
        line(top + 13, x, label("render") + value(String(format: "%5.1f ms", stats.render.last)))
        line(top + 14, x, label("reply ") + value(String(format: "%5.1f ms", stats.reply.last)))
        line(top + 15, x, label("skip  ") + value("\(stats.skipped)") + label("  err ") + value("\(stats.errors)"))
        if stats.errors > 0 { line(top + 16, x, "\u{1b}[38;5;196m\(stats.lastError.prefix(18))") }

        s += "\u{1b}[\(bottom);3H" + dim("q: quit | m: png/shm | +/-: fps | space: \(paused ? "resume" : "pause")") + "\u{1b}[0m\u{1b}[K"
        return s
    }

    private static func heading(_ t: String) -> String { "\u{1b}[1;38;5;205m\(t)\u{1b}[0m" }
    private static func label(_ t: String) -> String { "\u{1b}[38;5;244m\(t)\u{1b}[0m" }
    private static func value(_ t: String) -> String { "\u{1b}[38;5;252m\(t)\u{1b}[0m" }
    private static func dim(_ t: String) -> String { "\u{1b}[38;5;60m\(t)\u{1b}[0m" }
    private static func target(_ v: Float) -> String { "\u{1b}[38;5;213m" + String(format: " → %+5.1f°", v) + "\u{1b}[0m" }

    private static func bar(_ ratio: Float) -> String {
        let n = Int((min(max(ratio, 0), 1) * 10).rounded())
        return "\u{1b}[38;2;208;200;255m" + String(repeating: "█", count: n)
            + "\u{1b}[38;2;58;58;74m" + String(repeating: "█", count: 10 - n) + "\u{1b}[0m"
    }

    /// 青→紫→桃色
    private static func gradient(_ t: String) -> String {
        let stops: [(Double, Double, Double)] = [(66, 133, 244), (168, 85, 247), (217, 70, 239), (219, 60, 140)]
        let n = t.count
        return t.enumerated().map { i, c in
            let p = Double(i) / Double(max(n - 1, 1)) * Double(stops.count - 1)
            let k = min(Int(p), stops.count - 2)
            let f = p - Double(k)
            let (a, b) = (stops[k], stops[k + 1])
            let r = Int(a.0 + (b.0 - a.0) * f), g = Int(a.1 + (b.1 - a.1) * f), l = Int(a.2 + (b.2 - a.2) * f)
            return "\u{1b}[38;2;\(r);\(g);\(l)m\(c)"
        }.joined() + "\u{1b}[0m"
    }
}
