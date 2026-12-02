import SwiftUI
import GSShared

/// 操縦の画面（ステップ1・2：通信係とコントローラーの状態だけを出す）。
struct ControlView: View {
    @EnvironmentObject private var link: LinkModel

    var body: some View {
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
                    Text("非常停止を送り続けています")
                        .font(.headline)
                        .foregroundStyle(.red)
                    Spacer()
                    Button("非常停止を解除（機体の電源を入れ直した後）") { link.clearEstop() }
                }
            }
        }
        .padding(20)
    }

    private var linkRow: some View {
        HStack(spacing: 16) {
            Circle()
                .fill(linkColor)
                .frame(width: 12, height: 12)
            VStack(alignment: .leading, spacing: 2) {
                Text(linkText).font(.headline)
                Text(detailText).font(.caption).foregroundStyle(.secondary)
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
