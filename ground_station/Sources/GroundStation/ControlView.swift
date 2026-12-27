import SwiftUI
import GSShared

/// 操縦のタブ。飛行機のコックピットの計器のように、一目で分かるものを大きく出す（設計メモ4章）。
///
/// - 上：表示灯（状態と、注意が要るものだけ色がつく）
/// - 左：スロットル、真ん中：姿勢計とヨー、右：モーター・電圧
/// - 姿勢計は「外から見た向き」：機体の印が実物と同じ向きに傾く（ロール + で右が下がる）。
///   ピッチは空と地面の境目が上下する（機首が下がると境目が上がる）。目標は桃色の点線で重ねる
/// - 細かい数字（通し番号・届き方・スティックの生の値など）は一番下に小さく
struct ControlView: View {
    @EnvironmentObject private var link: LinkModel

    var body: some View {
        let record = freshRecord
        VStack(spacing: 12) {
            AnnunciatorPanel(record: record, status: link.status, logAge: link.status?.drone.lastLogAge, vLow: paramValue(120))
            HStack(alignment: .top, spacing: 20) {
                ThrottleTape(value: link.status?.command?.throttle, armLimit: paramValue(106) ?? 0.05)
                VStack(spacing: 10) {
                    AttitudeIndicator(
                        roll: record.map { angle($0.attitude, 0) },
                        pitch: record.map { angle($0.attitude, 1) },
                        targetRoll: record.map { angle($0.targetAttitude, 0) },
                        targetPitch: record.map { angle($0.targetAttitude, 1) },
                        limits: tiltLimits
                    )
                    HeadingTape(
                        yaw: record.map { angle($0.attitude, 2) },
                        target: record.map { angle($0.targetAttitude, 2) }
                    )
                    FlagRow(flags: link.status?.command?.flags ?? [], connected: link.status?.controllerConnected == true)
                }
                SidePanel(record: record, vLow: paramValue(120))
            }
            .frame(maxWidth: .infinity)
            Spacer(minLength: 0)
            if link.status?.estopLatched == true {
                estopRow
            }
            DetailsFooter()
        }
        .padding(16)
        .background(Color(white: 0.07))
        .environment(\.colorScheme, .dark)
    }

    /// 1 秒以内に届いた最新のログ（古ければ nil＝計器は「ログなし」）
    private var freshRecord: LogRecord? {
        guard let d = link.status?.drone, let r = d.latest, let age = d.lastLogAge, age < 1 else { return nil }
        return r
    }

    private func angle(_ a: [Float], _ i: Int) -> Float {
        i < a.count ? a[i] : 0
    }

    /// 機体から読めたパラメータの値（読めていなければ既定値）
    private func paramValue(_ id: UInt16) -> Float? {
        link.params?.entries[id]?.value ?? ParamTable.byID[id]?.defaultValue
    }

    private var tiltLimits: TiltLimits {
        TiltLimits(takeover: paramValue(100) ?? 0.5236, estop: paramValue(101) ?? 1.0472)
    }

    private var estopRow: some View {
        HStack {
            VStack(alignment: .leading, spacing: 2) {
                Text("非常停止を送り続けています")
                    .font(.headline)
                    .foregroundStyle(.red)
                Text("戻すには、先にここで解除してから、機体の電源を入れ直します（機体は電源を入れ直すまで非常停止のまま）")
                    .font(.caption)
                    .foregroundStyle(.secondary)
            }
            Spacer()
            Button("非常停止を解除") { link.clearEstop() }
        }
        .padding(10)
        .background(Color.red.opacity(0.15), in: RoundedRectangle(cornerRadius: 8))
    }
}

/// 取り上げ・非常停止の傾き [rad]
struct TiltLimits {
    var takeover: Float
    var estop: Float
}

private enum Cockpit {
    static let sky = Color(red: 0.20, green: 0.45, blue: 0.78)
    static let ground = Color(red: 0.52, green: 0.34, blue: 0.17)
    static let symbol = Color(red: 1.0, green: 0.82, blue: 0.10)
    static let target = Color(red: 1.0, green: 0.35, blue: 0.85)
    static let panel = Color(white: 0.12)
    static let frame = Color.white.opacity(0.15)
}

// MARK: - 表示灯

private struct AnnunciatorPanel: View {
    let record: LogRecord?
    let status: LinkStatus?
    let logAge: Double?
    let vLow: Float?

    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            HStack(spacing: 8) {
                Text(record.map { DroneText.state($0.state) } ?? "ログなし")
                    .font(.system(size: 22, weight: .bold))
                    .foregroundStyle(stateColor)
                    .frame(minWidth: 170, alignment: .leading)
                    .padding(.horizontal, 12)
                    .padding(.vertical, 4)
                    .background(RoundedRectangle(cornerRadius: 5).fill(Cockpit.panel))
                    .overlay(RoundedRectangle(cornerRadius: 5).stroke(Cockpit.frame))
                Light("機体の通信", on: commLost, color: .red)
                Light("コントローラー", on: status?.controllerConnected != true, color: .orange)
                Light("モーター", on: flags.contains(.motorsOn), color: .green)
                Light("PID取り上げ", on: (record?.takeoverReason ?? 0) != 0, color: .purple)
                Light("降下", on: record?.state == 4, color: .orange)
                Light("非常停止", on: record?.state == 5 || status?.estopLatched == true, color: .red)
                Light("飽和", on: flags.contains(.mixerSaturated), color: .orange)
                Light("電圧低下", on: lowVoltage, color: .orange)
                Spacer(minLength: 0)
            }
            if let reasons = reasonText {
                Text(reasons)
                    .font(.callout.weight(.semibold))
                    .foregroundStyle(.orange)
            }
        }
    }

    private var flags: LogFlags { LogFlags(rawValue: record?.flags ?? 0) }

    /// 機体からのログが 0.2 秒より古い（IP が未設定なら点けない）
    private var commLost: Bool {
        guard status?.drone.host != nil else { return false }
        guard let age = logAge else { return true }
        return age >= 0.2
    }

    private var lowVoltage: Bool {
        guard let r = record, let vLow else { return false }
        return Float(r.batteryMv) / 1000 < vLow
    }

    private var stateColor: Color {
        switch record?.state {
        case 3: return .green
        case 4: return .orange
        case 5: return .red
        case nil: return .gray
        default: return .white
        }
    }

    private var reasonText: String? {
        guard let r = record else {
            return status?.drone.host == nil ? "機体の IP が未設定です（設定のタブで入れる）" : nil
        }
        var parts: [String] = []
        if r.estopReason != 0 { parts.append("非常停止の理由：\(DroneText.estopReason(r.estopReason))") }
        if r.descentReason != 0 { parts.append("降下の理由：\(DroneText.descentReason(r.descentReason))") }
        if r.takeoverReason != 0 { parts.append("取り上げの理由：\(DroneText.takeoverReason(r.takeoverReason))") }
        return parts.isEmpty ? nil : parts.joined(separator: "　")
    }
}

private struct Light: View {
    let text: String
    let on: Bool
    let color: Color

    init(_ text: String, on: Bool, color: Color) {
        self.text = text
        self.on = on
        self.color = color
    }

    var body: some View {
        Text(text)
            .font(.system(size: 12, weight: .bold))
            .lineLimit(1)
            .padding(.horizontal, 8)
            .padding(.vertical, 8)
            .frame(minWidth: 76)
            .background(RoundedRectangle(cornerRadius: 4).fill(on ? color : Color.white.opacity(0.05)))
            .foregroundStyle(on ? Color.black : Color.white.opacity(0.35))
            .overlay(RoundedRectangle(cornerRadius: 4).stroke(Cockpit.frame))
    }
}

// MARK: - 姿勢計

/// 外から見た向きの姿勢計。
/// - ロール：黄色の機体の印が、実物と同じ向きに傾く（+ で右が下がる＝時計回り）。上の弧の目盛りは固定
/// - ピッチ：空と地面の境目が上下する（+ ＝機首下げで、境目が上がる）。横線の梯子は 10° ごと
/// - 目標：桃色の点線（機体の印の形と、境目の位置）。今の姿勢と重なれば目標どおり
/// - 弧の目盛り：橙が PID の取り上げ、赤が非常停止の傾き（機体の設定値）
private struct AttitudeIndicator: View {
    let roll: Float?
    let pitch: Float?
    let targetRoll: Float?
    let targetPitch: Float?
    let limits: TiltLimits

    private let size: CGFloat = 290
    /// 1° あたりの画素（上下 ±45° が見える）
    private var k: CGFloat { size / 2 / 45 }

    var body: some View {
        VStack(spacing: 6) {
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
            HStack {
                readout("ロール", roll, targetRoll)
                Spacer()
                readout("ピッチ", pitch, targetPitch)
            }
            .frame(width: size)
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
            Text("左")
            Spacer()
            Text("右")
        }
        .font(.caption.weight(.bold))
        .foregroundStyle(.white.opacity(0.8))
        .padding(.horizontal, 10)
        .offset(y: -30)
        .frame(width: size, height: size)
    }

    private func readout(_ name: String, _ v: Float?, _ t: Float?) -> some View {
        HStack(spacing: 6) {
            Text(name).foregroundStyle(.secondary)
            Text(v.map { String(format: "%+.1f°", $0 * 180 / .pi) } ?? "—")
                .font(.title3.weight(.semibold).monospacedDigit())
                .foregroundStyle(Cockpit.symbol)
            Text(t.map { String(format: "目標 %+.1f°", $0 * 180 / .pi) } ?? "")
                .font(.callout.monospacedDigit())
                .foregroundStyle(Cockpit.target)
        }
    }
}

// MARK: - ヨー

/// ヨーの帯。真ん中の三角が今の向き。ヨー + は機首が左へ回る向きなので、目盛りの数は左ほど大きい
/// （目標の印が左にあれば、左へ回せばよい）。
private struct HeadingTape: View {
    let yaw: Float?
    let target: Float?

    private let width: CGFloat = 290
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
        .frame(width: width, height: 44)
        .clipShape(RoundedRectangle(cornerRadius: 6))
        .overlay(alignment: .trailing) {
            Text(yaw.map { String(format: "ヨー %+.0f°", $0 * 180 / .pi) } ?? "ヨー —")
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

// MARK: - スロットル

/// スロットルの縦の目盛り（離しても値が残るので、いつも目に入るように大きく）。
/// 白い線はアームできる上限（これ以下でないとアームできない）。
private struct ThrottleTape: View {
    let value: Float?
    let armLimit: Float

    private let height: CGFloat = 280

    var body: some View {
        let v = CGFloat(min(max(value ?? 0, 0), 1))
        VStack(spacing: 6) {
            Text("スロットル").font(.headline)
            ZStack(alignment: .bottom) {
                RoundedRectangle(cornerRadius: 6).fill(Cockpit.panel)
                RoundedRectangle(cornerRadius: 6)
                    .fill(v > CGFloat(armLimit) ? Color.green : Color.gray)
                    .frame(height: height * v)
                VStack(spacing: 0) {
                    ForEach(0..<10, id: \.self) { _ in
                        Spacer()
                        Rectangle().fill(Color.white.opacity(0.25)).frame(height: 1)
                    }
                }
                Rectangle()
                    .fill(Color.white)
                    .frame(height: 2)
                    .offset(y: -height * CGFloat(armLimit))
            }
            .frame(width: 60, height: height)
            .overlay(RoundedRectangle(cornerRadius: 6).stroke(Cockpit.frame))
            Text(value.map { String(format: "%.0f%%", $0 * 100) } ?? "—")
                .font(.system(size: 32, weight: .bold, design: .rounded))
                .monospacedDigit()
            Text("LB で 0").font(.caption).foregroundStyle(.secondary)
        }
        .frame(width: 110)
    }
}

// MARK: - 右：モーターと電源

private struct SidePanel: View {
    let record: LogRecord?
    let vLow: Float?

    var body: some View {
        let saturated = record.map { LogFlags(rawValue: $0.flags).contains(.mixerSaturated) } ?? false
        VStack(alignment: .leading, spacing: 14) {
            VStack(alignment: .leading, spacing: 6) {
                Text("デューティ（上限 0.6）" + (saturated ? "　飽和" : ""))
                    .font(.headline)
                    .foregroundStyle(saturated ? Color.red : Color.primary)
                MotorLayout(duty: record?.duty ?? [])
            }
            Divider()
            VStack(alignment: .leading, spacing: 4) {
                Text("電圧").font(.headline)
                Text(record.map { String(format: "%.2f V", Double($0.batteryMv) / 1000) } ?? "—")
                    .font(.system(size: 30, weight: .bold, design: .rounded))
                    .monospacedDigit()
                    .foregroundStyle(voltageColor)
                if let vLow {
                    Text(String(format: "警告 %.2f V 未満", vLow)).font(.caption).foregroundStyle(.secondary)
                }
            }
            VStack(alignment: .leading, spacing: 4) {
                Text("制御器").font(.headline)
                Text(record.map { DroneText.controller($0.activeController) } ?? "—")
                    .font(.title3.weight(.semibold))
            }
            Spacer(minLength: 0)
        }
        .frame(width: 230, alignment: .topLeading)
    }

    private var voltageColor: Color {
        guard let r = record, let vLow else { return .primary }
        return Float(r.batteryMv) / 1000 < vLow ? .orange : .primary
    }
}

/// 4つのモーターを、上から見た機体の並びで出す（機首が上）。
/// 並びと回る向きは設計メモの符号表どおり：右前 M2・左前 M4・右後ろ M1・左後ろ M3、M1 と M4 が時計回り。
private struct MotorLayout: View {
    let duty: [Float]

    var body: some View {
        VStack(spacing: 4) {
            Label("前（機首）", systemImage: "arrow.up")
                .font(.caption.weight(.semibold))
            Grid(horizontalSpacing: 36, verticalSpacing: 8) {
                GridRow {
                    bar(4, "左前", clockwise: true)
                    bar(2, "右前", clockwise: false)
                }
                GridRow {
                    bar(3, "左後ろ", clockwise: false)
                    bar(1, "右後ろ", clockwise: true)
                }
            }
            Text("上から見た並び。↻ は上から見て時計回り")
                .font(.caption2)
                .foregroundStyle(.secondary)
        }
        .frame(maxWidth: .infinity)
    }

    private func bar(_ motor: Int, _ place: String, clockwise: Bool) -> some View {
        let i = motor - 1
        return DutyBar(label: "M\(motor) \(place) \(clockwise ? "↻" : "↺")",
                       value: i < duty.count ? duty[i] : 0)
    }
}

private struct DutyBar: View {
    let label: String
    let value: Float
    var height: CGFloat = 70

    var body: some View {
        VStack(spacing: 2) {
            ZStack(alignment: .bottom) {
                RoundedRectangle(cornerRadius: 3).fill(Cockpit.panel)
                RoundedRectangle(cornerRadius: 3)
                    .fill(value >= 0.59 ? Color.red : Color.green)
                    .frame(height: height * CGFloat(min(max(value / 0.6, 0), 1)))
            }
            .frame(width: 26, height: height)
            .overlay(RoundedRectangle(cornerRadius: 3).stroke(Cockpit.frame))
            Text(label).font(.caption2)
            Text(String(format: "%.2f", value)).font(.caption.monospacedDigit())
        }
    }
}

// MARK: - 送っている旗

private struct FlagRow: View {
    let flags: ControlFlags
    let connected: Bool

    var body: some View {
        HStack(spacing: 8) {
            badge("アーム要求 (A)", on: flags.contains(.armRequest), color: .green)
            badge("ディスアーム (X)", on: flags.contains(.disarm), color: .blue)
            badge("PIDへ (Y)", on: flags.contains(.takeoverPID), color: .purple)
            badge("非常停止 (B)", on: flags.contains(.estop), color: .red)
        }
        .opacity(connected ? 1 : 0.4)
    }

    private func badge(_ text: String, on: Bool, color: Color) -> some View {
        Text(text)
            .font(.callout.weight(.semibold))
            .padding(.horizontal, 8)
            .padding(.vertical, 4)
            .background(on ? color : Color.white.opacity(0.08), in: Capsule())
            .foregroundStyle(on ? Color.white : Color.secondary)
    }
}

// MARK: - 一番下の細かい数字

private struct DetailsFooter: View {
    @EnvironmentObject private var link: LinkModel
    @AppStorage("showDetails") private var showDetails = false

    var body: some View {
        DisclosureGroup("詳しい数字（通信の様子・スティックの生の値・処理時間）", isExpanded: $showDetails) {
            details
        }
        .font(.caption)
        .foregroundStyle(.secondary)
    }

    private var details: some View {
        VStack(alignment: .leading, spacing: 2) {
            Text(linkLine)
            if let d = link.status?.drone {
                Text(droneLine(d))
            }
            if let s = link.status {
                Text(String(format: "スティック（生の値）左 x %+.2f y %+.2f　右 x %+.2f y %+.2f",
                            s.pad.leftX, s.pad.leftY, s.pad.rightX, s.pad.rightY))
            }
            if let r = link.status?.recording, let path = r.file {
                Text((r.active ? "記録中：" : "最後の記録：") + path).textSelection(.enabled)
            }
        }
        .font(.caption.monospacedDigit())
        .foregroundStyle(.secondary)
        .frame(maxWidth: .infinity, alignment: .leading)
    }

    private var linkLine: String {
        guard let s = link.status, let age = link.statusAge else { return link.helperMessage }
        if age >= 0.2 { return String(format: "通信係から %.1f 秒届いていません", age) }
        return String(
            format: "通信係：通し番号 %u　取りこぼし %llu　周期の遅れ（直近最大）%.1f ms　コントローラーの切断 %u 回　%@",
            s.seq, link.missedStatus, s.maxTickLateMs, s.controllerDisconnects, s.controllerName ?? ""
        )
    }

    private func droneLine(_ d: DroneLinkStatus) -> String {
        let sending: String = switch d.sending {
        case .control: "操縦を送信中"
        case .watch: "見ているだけ（5Hz）"
        case .nothing: "送っていない"
        }
        let age = d.lastLogAge.map { String(format: "%.2f 秒前", $0) } ?? "なし"
        var line = "機体：\(sending)　最後のログ \(age)　レコード \(d.records)　届かなかった \(d.missingRecords)　重なり \(d.duplicatePackets)　壊れた \(d.badPackets)"
        if let r = d.latest {
            line += "　処理時間 \(r.procUs) µs　INT1の取りこぼし \(r.int1Missed)　機体が捨てたログ \(r.droppedTotal)"
        }
        return line
    }
}
