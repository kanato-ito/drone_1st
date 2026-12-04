import SwiftUI
import GSShared

/// 操縦の画面（ステップ1・2：通信係とコントローラーの状態だけを出す）。
struct ControlView: View {
    @EnvironmentObject private var link: LinkModel

    var body: some View {
        HStack(alignment: .top, spacing: 20) {
            controllerColumn
                .frame(minWidth: 480, maxWidth: .infinity, alignment: .topLeading)
            Divider()
            DronePanel()
                .frame(width: 340, alignment: .topLeading)
        }
        .padding(20)
    }

    private var controllerColumn: some View {
        VStack(alignment: .leading, spacing: 16) {
            linkRow
            Divider()
            if let status = link.status, status.controllerConnected, let command = status.command {
                HStack(alignment: .top, spacing: 24) {
                    ThrottleGauge(value: command.throttle)
                    VStack(alignment: .leading, spacing: 12) {
                        FlagRow(flags: command.flags)
                        TargetTable(command: command)
                        StickTable(pad: status.pad)
                    }
                }
            } else {
                Text(link.status == nil ? "通信係からの知らせを待っています" : "コントローラーがつながっていません（送信は止まっています）")
                    .font(.title3)
                    .foregroundStyle(.orange)
            }
            Spacer()
            if link.status?.estopLatched == true {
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
            }
        }
    }

    private var linkRow: some View {
        HStack(spacing: 16) {
            Circle()
                .fill(linkColor)
                .frame(width: 12, height: 12)
            VStack(alignment: .leading, spacing: 2) {
                Text(linkText).font(.headline)
                Text(detailText).font(.caption).foregroundStyle(.secondary)
                if let path = link.status?.logFile {
                    Text("記録：\(path)")
                        .font(.caption)
                        .foregroundStyle(.secondary)
                        .textSelection(.enabled)
                }
            }
        }
    }

    private var linkColor: Color {
        guard let age = link.statusAge else { return .gray }
        return age < 0.2 ? .green : .red
    }

    private var linkText: String {
        guard let age = link.statusAge else { return link.helperMessage }
        if age >= 0.2 { return String(format: "通信係から %.1f 秒届いていません", age) }
        if let name = link.status?.controllerName { return "通信係：動作中　コントローラー：\(name)" }
        return "通信係：動作中"
    }

    private var detailText: String {
        guard let s = link.status else { return "" }
        return String(
            format: "通し番号 %u　取りこぼし %llu　周期の遅れ（直近最大）%.1f ms　コントローラーの切断 %u 回",
            s.seq, link.missedStatus, s.maxTickLateMs, s.controllerDisconnects
        )
    }
}

/// 機体の様子（ログの最新値と、届き方）。
private struct DronePanel: View {
    @EnvironmentObject private var link: LinkModel
    @State private var hostText = ""
    @State private var hostError = false

    var body: some View {
        VStack(alignment: .leading, spacing: 12) {
            Text("機体").font(.title3.weight(.semibold))
            hostRow
            if let d = link.status?.drone {
                arrival(d)
                if let r = d.latest, (d.lastLogAge ?? 99) < 1 {
                    RecordView(record: r)
                } else {
                    Text(d.host == nil ? "機体の IP が未設定です" : "機体からログが届いていません")
                        .foregroundStyle(.orange)
                }
            }
            Spacer()
        }
        .onAppear { hostText = link.droneHost }
    }

    private var hostRow: some View {
        HStack {
            Text("IP")
            TextField("192.168.x.x（にせの機体は 127.0.0.1）", text: $hostText)
                .textFieldStyle(.roundedBorder)
                .frame(width: 170)
                .onSubmit(apply)
            Button("適用", action: apply)
        }
        .foregroundStyle(hostError ? Color.red : Color.primary)
    }

    private func apply() {
        hostError = !link.setDroneHost(hostText)
    }

    private func arrival(_ d: DroneLinkStatus) -> some View {
        let sending: String = switch d.sending {
        case .control: "操縦を送信中"
        case .watch: "見ているだけ（5Hz）"
        case .nothing: "送っていない"
        }
        let age = d.lastLogAge.map { String(format: "%.2f 秒前", $0) } ?? "なし"
        return VStack(alignment: .leading, spacing: 2) {
            Text(sending).font(.headline)
            Text("最後のログ \(age)　レコード \(d.records)")
            Text("届かなかったレコード \(d.missingRecords)　壊れたパケット \(d.badPackets)")
        }
        .font(.caption)
        .foregroundStyle(.secondary)
    }
}

private struct RecordView: View {
    let record: LogRecord

    var body: some View {
        let flags = LogFlags(rawValue: record.flags)
        VStack(alignment: .leading, spacing: 10) {
            Text(DroneText.state(record.state))
                .font(.system(size: 26, weight: .bold))
                .foregroundStyle(stateColor)
            if record.estopReason != 0 {
                Text("非常停止の理由：\(DroneText.estopReason(record.estopReason))").foregroundStyle(.red)
            }
            if record.descentReason != 0 {
                Text("降下の理由：\(DroneText.descentReason(record.descentReason))").foregroundStyle(.orange)
            }
            if record.takeoverReason != 0 {
                Text("PIDが取り上げた理由：\(DroneText.takeoverReason(record.takeoverReason))").foregroundStyle(.purple)
            }
            Grid(alignment: .leading, horizontalSpacing: 14, verticalSpacing: 4) {
                GridRow {
                    Text("")
                    Text("姿勢").font(.headline)
                    Text("目標").font(.headline)
                }
                angleRow("ロール", 0)
                angleRow("ピッチ", 1)
                angleRow("ヨー", 2)
            }
            Text(String(format: "電圧 %.2f V　制御器 %@", Double(record.batteryMv) / 1000, DroneText.controller(record.activeController)))
            VStack(alignment: .leading, spacing: 4) {
                Text("デューティ（上限 0.6）" + (flags.contains(.mixerSaturated) ? "　飽和" : ""))
                    .foregroundStyle(flags.contains(.mixerSaturated) ? Color.red : Color.primary)
                HStack(alignment: .bottom, spacing: 10) {
                    ForEach(0..<4, id: \.self) { i in
                        DutyBar(label: "M\(i + 1)", value: i < record.duty.count ? record.duty[i] : 0)
                    }
                }
            }
            Text("処理時間 \(record.procUs) µs　INT1の取りこぼし \(record.int1Missed)　機体が捨てたログ \(record.droppedTotal)")
                .font(.caption)
                .foregroundStyle(.secondary)
        }
    }

    private var stateColor: Color {
        switch record.state {
        case 3: return .green
        case 4: return .orange
        case 5: return .red
        default: return .primary
        }
    }

    private func angleRow(_ name: String, _ i: Int) -> some View {
        GridRow {
            Text(name)
            Text(deg(record.attitude, i)).monospacedDigit()
            Text(deg(record.targetAttitude, i)).monospacedDigit().foregroundStyle(.secondary)
        }
    }

    private func deg(_ a: [Float], _ i: Int) -> String {
        String(format: "%+6.1f°", (i < a.count ? a[i] : 0) * 180 / .pi)
    }
}

private struct DutyBar: View {
    let label: String
    let value: Float

    var body: some View {
        VStack(spacing: 2) {
            ZStack(alignment: .bottom) {
                RoundedRectangle(cornerRadius: 3).fill(Color.secondary.opacity(0.15))
                RoundedRectangle(cornerRadius: 3)
                    .fill(value >= 0.59 ? Color.red : Color.accentColor)
                    .frame(height: 80 * CGFloat(min(max(value / 0.6, 0), 1)))
            }
            .frame(width: 22, height: 80)
            Text(label).font(.caption2)
            Text(String(format: "%.2f", value)).font(.caption2).monospacedDigit()
        }
    }
}

/// スロットルを大きく出す（離しても値が残るので、いつも目に入るように）。
private struct ThrottleGauge: View {
    let value: Float

    var body: some View {
        VStack(spacing: 8) {
            Text("スロットル").font(.headline)
            ZStack(alignment: .bottom) {
                RoundedRectangle(cornerRadius: 6).fill(Color.secondary.opacity(0.15))
                RoundedRectangle(cornerRadius: 6)
                    .fill(value > 0.05 ? Color.accentColor : Color.secondary)
                    .frame(height: 220 * CGFloat(value))
            }
            .frame(width: 56, height: 220)
            Text(String(format: "%.0f%%", value * 100))
                .font(.system(size: 34, weight: .bold, design: .rounded))
                .monospacedDigit()
            Text("LB で 0").font(.caption).foregroundStyle(.secondary)
        }
    }
}

private struct FlagRow: View {
    let flags: ControlFlags

    var body: some View {
        HStack(spacing: 8) {
            badge("アーム要求 (A)", on: flags.contains(.armRequest), color: .green)
            badge("ディスアーム (X)", on: flags.contains(.disarm), color: .blue)
            badge("PIDへ (Y)", on: flags.contains(.takeoverPID), color: .purple)
            badge("非常停止 (B)", on: flags.contains(.estop), color: .red)
        }
    }

    private func badge(_ text: String, on: Bool, color: Color) -> some View {
        Text(text)
            .font(.callout.weight(.semibold))
            .padding(.horizontal, 8)
            .padding(.vertical, 4)
            .background(on ? color : Color.secondary.opacity(0.12), in: Capsule())
            .foregroundStyle(on ? Color.white : Color.secondary)
    }
}

private struct TargetTable: View {
    let command: ControlCommand

    var body: some View {
        Grid(alignment: .leading, horizontalSpacing: 16, verticalSpacing: 4) {
            GridRow {
                Text("目標").font(.headline)
                Text("")
            }
            row("ロール", command.roll)
            row("ピッチ", command.pitch)
            row("ヨー", command.yaw)
        }
    }

    private func row(_ name: String, _ radians: Float) -> some View {
        GridRow {
            Text(name)
            Text(String(format: "%+6.1f°", radians * 180 / .pi)).monospacedDigit()
        }
    }
}

private struct StickTable: View {
    let pad: GamepadSnapshot

    var body: some View {
        Grid(alignment: .leading, horizontalSpacing: 16, verticalSpacing: 4) {
            GridRow {
                Text("スティック（生の値）").font(.headline)
                    .gridCellColumns(3)
            }
            GridRow {
                Text("左")
                Text(String(format: "x %+.2f", pad.leftX)).monospacedDigit()
                Text(String(format: "y %+.2f", pad.leftY)).monospacedDigit()
            }
            GridRow {
                Text("右")
                Text(String(format: "x %+.2f", pad.rightX)).monospacedDigit()
                Text(String(format: "y %+.2f", pad.rightY)).monospacedDigit()
            }
        }
        .foregroundStyle(.secondary)
    }
}
