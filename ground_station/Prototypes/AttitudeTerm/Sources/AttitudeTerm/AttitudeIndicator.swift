import SwiftUI

// 本番の ControlView.swift の姿勢計を写したもの（試作なので共有にはしていない）。
// 違いは、姿勢計の数字の欄を外したこと（数字はターミナルの文字で出す）と、警告のほかの文字を英語にしたことだけ。


/// 取り上げ・非常停止の傾き [rad]
struct TiltLimits {
    var takeover: Float
    var estop: Float
}

enum Cockpit {
    static let sky = Color(red: 0.20, green: 0.45, blue: 0.78)
    static let ground = Color(red: 0.52, green: 0.34, blue: 0.17)
    static let symbol = Color(red: 1.0, green: 0.82, blue: 0.10)
    static let target = Color(red: 1.0, green: 0.35, blue: 0.85)
    static let panel = Color(white: 0.12)
    static let frame = Color.white.opacity(0.15)
}

/// 外から見た向きの姿勢計。
/// - ロール：黄色の機体の印が、実物と同じ向きに傾く（+ で右が下がる＝時計回り）。上の弧の目盛りは固定
/// - ピッチ：空と地面の境目が上下する（+ ＝機首下げで、境目が上がる）。横線の梯子は 10° ごと
/// - 目標：桃色の点線（機体の印の形と、境目の位置）。今の姿勢と重なれば目標どおり
/// - 弧の目盛り：橙が PID の取り上げ、赤が非常停止の傾き（機体の設定値）
struct AttitudeIndicator: View {
    let roll: Float?
    let pitch: Float?
    let targetRoll: Float?
    let targetPitch: Float?
    let limits: TiltLimits

    static let side: CGFloat = 290
    private let size = AttitudeIndicator.side
    /// 1° あたりの画素（上下 ±45° が見える）
    private var k: CGFloat { size / 2 / 45 }

    var body: some View {
        VStack(spacing: 0) {
            ZStack {
                horizon
                rollScale
                if let targetRoll {
                    aircraft(color: Cockpit.target, dashed: true)
                        .rotationEffect(.radians(Double(targetRoll)))
                }
                aircraft(color: Cockpit.symbol, dashed: false)
                    .rotationEffect(.radians(Double(roll ?? 0)))
                sideLabels
                if roll == nil {
                    Color.black.opacity(0.55)
                    Text("ログなし").font(.title2.weight(.bold)).foregroundStyle(.gray)
                }
            }
            .frame(width: size, height: size)
            .clipShape(RoundedRectangle(cornerRadius: 14))
            .overlay(RoundedRectangle(cornerRadius: 14).stroke(Cockpit.frame, lineWidth: 2))
        }
    }

    /// 機首上げの角度 [°]（ピッチは + が機首下げなので符号を反転）
    private func noseUp(_ p: Float?) -> CGFloat {
        CGFloat(-(p ?? 0) * 180 / .pi)
    }

    private var horizon: some View {
        let offset = noseUp(pitch) * k
        return ZStack {
            VStack(spacing: 0) {
                Cockpit.sky
                Cockpit.ground
            }
            .frame(width: size, height: size * 4)
            .offset(y: offset)
            ladder.offset(y: offset)
            // 目標の境目（点線）
            if let targetPitch {
                Path { p in
                    p.move(to: CGPoint(x: 0, y: size / 2))
                    p.addLine(to: CGPoint(x: size, y: size / 2))
                }
                .stroke(Cockpit.target, style: StrokeStyle(lineWidth: 2, dash: [8, 5]))
                .frame(width: size, height: size)
                .offset(y: noseUp(targetPitch) * k)
            }
        }
        .frame(width: size, height: size)
    }

    /// 10° ごとの横線（境目より上は実線、下は点線）
    private var ladder: some View {
        ZStack {
            Rectangle().fill(Color.white).frame(width: size, height: 2)
            ForEach([-40, -30, -20, -10, 10, 20, 30, 40], id: \.self) { a in
                let w: CGFloat = abs(a) % 20 == 0 ? size * 0.33 : size * 0.2
                HStack(spacing: 6) {
                    Text("\(abs(a))").font(.caption2.monospacedDigit())
                    Path { p in
                        p.move(to: CGPoint(x: 0, y: 1))
                        p.addLine(to: CGPoint(x: w, y: 1))
                    }
                    .stroke(Color.white, style: StrokeStyle(lineWidth: 1.5, dash: a < 0 ? [6, 4] : []))
                    .frame(width: w, height: 2)
                    Text("\(abs(a))").font(.caption2.monospacedDigit())
                }
                .foregroundStyle(.white)
                .offset(y: -CGFloat(a) * k)
            }
        }
    }

    /// 上の弧の目盛り（固定）。0・±10・±20 は白、取り上げは橙、非常停止は赤
    private var rollScale: some View {
        let r = size / 2 - 14
        let takeover = Double(limits.takeover) * 180 / .pi
        let estop = Double(limits.estop) * 180 / .pi
        let marks: [(Double, Color, CGFloat)] = [
            (0, .white, 16), (10, .white, 9), (-10, .white, 9), (20, .white, 9), (-20, .white, 9),
            (takeover, .orange, 16), (-takeover, .orange, 16), (estop, .red, 18), (-estop, .red, 18),
        ]
        return ZStack {
            ForEach(Array(marks.enumerated()), id: \.offset) { _, m in
                Rectangle()
                    .fill(m.1)
                    .frame(width: 3, height: m.2)
                    .offset(y: -r + m.2 / 2)
                    .rotationEffect(.degrees(m.0))
            }
        }
        .frame(width: size, height: size)
    }

    /// 機体の印（後ろから見た形）。上に三角があり、弧の目盛りを指す
    private func aircraft(color: Color, dashed: Bool) -> some View {
        let c = size / 2
        let r = size / 2 - 14
        let wing = size * 0.36
        let style = StrokeStyle(lineWidth: dashed ? 2.5 : 6, lineCap: .round, lineJoin: .round, dash: dashed ? [7, 5] : [])
        return ZStack {
            Path { p in
                // 左の翼
                p.move(to: CGPoint(x: c - wing, y: c))
                p.addLine(to: CGPoint(x: c - size * 0.11, y: c))
                p.addLine(to: CGPoint(x: c - size * 0.06, y: c + size * 0.045))
                // 右の翼
                p.move(to: CGPoint(x: c + wing, y: c))
                p.addLine(to: CGPoint(x: c + size * 0.11, y: c))
                p.addLine(to: CGPoint(x: c + size * 0.06, y: c + size * 0.045))
            }
            .stroke(color, style: style)
            if !dashed {
                Circle().fill(color).frame(width: 10, height: 10)
                // 右の翼の端の印（どちらが右か分かるように）
                Circle().fill(color).frame(width: 14, height: 14).offset(x: wing)
            }
            // 弧を指す三角
            Path { p in
                p.move(to: CGPoint(x: c, y: c - r + 20))
                p.addLine(to: CGPoint(x: c - 9, y: c - r + 36))
                p.addLine(to: CGPoint(x: c + 9, y: c - r + 36))
                p.closeSubpath()
            }
            .stroke(color, style: StrokeStyle(lineWidth: dashed ? 2 : 3, dash: dashed ? [4, 3] : []))
        }
        .frame(width: size, height: size)
    }

    private var sideLabels: some View {
        HStack {
            Text("L")
            Spacer()
            Text("R")
        }
        .font(.caption.weight(.bold))
        .foregroundStyle(.white.opacity(0.8))
        .padding(.horizontal, 10)
        .offset(y: -30)
        .frame(width: size, height: size)
    }
}

/// ヨーの帯。真ん中の三角が今の向き。ヨー + は機首が左へ回る向きなので、目盛りの数は左ほど大きい
/// （目標の印が左にあれば、左へ回せばよい）。
struct HeadingTape: View {
    let yaw: Float?
    let target: Float?

    private let width = AttitudeIndicator.side
    static let height: CGFloat = 44
    private let span: Double = 90
    private var k: CGFloat { width / CGFloat(2 * span) }

    var body: some View {
        let y = Double(yaw ?? 0) * 180 / .pi
        ZStack(alignment: .top) {
            RoundedRectangle(cornerRadius: 6).fill(Cockpit.panel)
            ForEach(ticks(around: y), id: \.self) { h in
                let x = width / 2 - CGFloat(Double(h) - y) * k
                VStack(spacing: 1) {
                    Rectangle().fill(Color.white.opacity(0.8)).frame(width: 1.5, height: h % 30 == 0 ? 12 : 6)
                    if h % 30 == 0 {
                        Text("\(wrap(h))").font(.caption2.monospacedDigit()).foregroundStyle(.white.opacity(0.8))
                    }
                }
                .position(x: x, y: h % 30 == 0 ? 14 : 3)
            }
            if let target {
                let d = wrapDiff(Double(target) * 180 / .pi - y)
                if abs(d) <= span {
                    Rectangle()
                        .fill(Cockpit.target)
                        .frame(width: 4, height: 18)
                        .position(x: width / 2 - CGFloat(d) * k, y: 22)
                }
            }
            Path { p in
                p.move(to: CGPoint(x: width / 2, y: 30))
                p.addLine(to: CGPoint(x: width / 2 - 7, y: 42))
                p.addLine(to: CGPoint(x: width / 2 + 7, y: 42))
                p.closeSubpath()
            }
            .fill(Cockpit.symbol)
        }
        .frame(width: width, height: Self.height)
        .clipShape(RoundedRectangle(cornerRadius: 6))
        .overlay(alignment: .trailing) {
            Text(yaw.map { String(format: "Yaw %+.0f°", $0 * 180 / .pi) } ?? "Yaw —")
                .font(.caption.monospacedDigit())
                .foregroundStyle(Cockpit.symbol)
                .padding(.trailing, 6)
                .offset(y: 12)
        }
    }

    private func ticks(around y: Double) -> [Int] {
        let lo = Int(((y - span) / 10).rounded(.down)) * 10
        let hi = Int(((y + span) / 10).rounded(.up)) * 10
        return Array(stride(from: lo, through: hi, by: 10))
    }

    private func wrap(_ h: Int) -> Int {
        var v = h % 360
        if v > 180 { v -= 360 }
        if v <= -180 { v += 360 }
        return v
    }

    private func wrapDiff(_ d: Double) -> Double {
        var v = d.truncatingRemainder(dividingBy: 360)
        if v > 180 { v -= 360 }
        if v < -180 { v += 360 }
        return v
    }
}

/// ターミナルに出す1枚の絵：姿勢計と、その下のヨーの帯。
struct InstrumentPanel: View {
    let attitude: FakeAttitude

    private static let spacing: CGFloat = 10
    static let size = CGSize(width: AttitudeIndicator.side,
                             height: AttitudeIndicator.side + spacing + HeadingTape.height)

    var body: some View {
        VStack(spacing: Self.spacing) {
            AttitudeIndicator(
                roll: attitude.roll,
                pitch: attitude.pitch,
                targetRoll: attitude.targetRoll,
                targetPitch: attitude.targetPitch,
                limits: TiltLimits(takeover: 0.5236, estop: 1.0472)
            )
            HeadingTape(yaw: attitude.yaw, target: attitude.targetYaw)
        }
        .frame(width: Self.size.width, height: Self.size.height)
    }
}
