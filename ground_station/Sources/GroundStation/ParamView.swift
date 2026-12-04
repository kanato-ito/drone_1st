import AppKit
import SwiftUI
import UniformTypeIdentifiers
import GSShared

/// パラメータのタブ（設計メモ5章）。
/// - 機体の今の値を出す。書き換えた欄は黄色になり、「変更を送る」でまとめて送る
/// - 変えられるのは、設定の接続があって機体が飛行指示待機のときだけ（それ以外は欄を触れない）
/// - 拒否された欄は書き換えを残し、赤い印と理由（欄にカーソルを置くと出る）を見せる
/// - 値の組を Mac に保存し、読み込むと欄に入る（送るのは確かめてから）
struct ParamView: View {
    @EnvironmentObject private var link: LinkModel
    @State private var edits = ParamEdits()
    @State private var notice: String?

    private var entries: [UInt16: ParamEntry] { link.params?.entries ?? [:] }
    private var connected: Bool { link.params?.connection == .connected }
    private var canChange: Bool { connected && link.droneInStandby }

    var body: some View {
        let changed = edits.changedIDs(entries)
        let invalid = edits.invalidIDs()
        VStack(alignment: .leading, spacing: 10) {
            header(changed: changed, invalid: invalid)
            if link.params?.droneRebooted == true {
                rebootBanner
            }
            Divider()
            ScrollView {
                VStack(alignment: .leading, spacing: 24) {
                    pidSection
                    ForEach(ParamGroup.allCases.filter { $0 != .pid }, id: \.self) { group in
                        groupSection(group)
                    }
                }
                .padding(.vertical, 4)
                .padding(.trailing, 12)
                .frame(maxWidth: .infinity, alignment: .leading)
            }
        }
        .padding(16)
        .onChange(of: link.params) { _, new in
            if let new { edits.reconcile(with: new) }
        }
    }

    // MARK: - 上の部分

    private func header(changed: [UInt16], invalid: [UInt16]) -> some View {
        VStack(alignment: .leading, spacing: 6) {
            HStack(spacing: 8) {
                Text(connectionText)
                    .font(.headline)
                    .foregroundStyle(connected ? Color.primary : Color.orange)
                if let p = link.params, p.inFlight + p.queued > 0 {
                    ProgressView().controlSize(.small)
                    Text("やり取り中 \(p.inFlight + p.queued) 件").foregroundStyle(.secondary)
                }
            }
            Text(changeText)
                .foregroundStyle(canChange ? Color.green : Color.orange)
            HStack(spacing: 10) {
                Button("変更を送る（\(changed.count) 件）") { send() }
                    .keyboardShortcut(.return, modifiers: .command)
                    .disabled(!canChange || changed.isEmpty || !invalid.isEmpty)
                Button("変更を取り消す") {
                    edits.discardAll()
                    notice = nil
                }
                .disabled(edits.texts.isEmpty)
                Button("全部読み直す") { link.readParams() }
                    .disabled(!connected)
                Divider().frame(height: 18)
                Button("表示中の値を保存…") { saveSet() }
                Button("値の組を読み込む…") { loadSet() }
            }
            if !invalid.isEmpty {
                Text("読めない値か、条件に合わない値が \(invalid.count) 件あります（赤い枠の欄）。直すまで送れません")
                    .foregroundStyle(.red)
            }
            let rejected = rejectedTexts()
            if !rejected.isEmpty {
                Text("受け付けられなかった変更：" + rejected.joined(separator: "、"))
                    .foregroundStyle(.red)
                    .textSelection(.enabled)
            }
            if let notice {
                Text(notice)
                    .foregroundStyle(.secondary)
                    .textSelection(.enabled)
            }
        }
    }

    private var connectionText: String {
        let target = "\(link.params?.host ?? "?"):\(ParamWire.port)"
        switch link.params?.connection {
        case nil: return "設定：通信係からの知らせを待っています"
        case .noHost: return "設定：機体の IP が未設定です（操縦のタブの右で設定）"
        case .connecting: return "設定：\(target) へつないでいます…"
        case .connected: return "設定：\(target) につながっています"
        case .failed(let reason): return "設定：\(target) につながりません（\(reason)）。2 秒ごとに試します"
        }
    }

    private var changeText: String {
        if canChange { return "変更できます（機体は飛行指示待機）" }
        if !connected { return "変更できません：設定の接続がありません" }
        guard let d = link.status?.drone, let r = d.latest, let age = d.lastLogAge, age < 1 else {
            return "変更できません：機体の状態が分かりません（ログが届いていません）"
        }
        var text = "変更できません：いまは「\(DroneText.state(r.state))」です。変更は飛行指示待機のときだけです"
        if r.state == 1 { text += "（コントローラーをつなぐと飛行指示待機になります）" }
        return text
    }

    private var rebootBanner: some View {
        HStack(spacing: 10) {
            Image(systemName: "exclamationmark.triangle.fill")
                .foregroundStyle(.orange)
            Text("機体が再起動しました。パラメータは既定値に戻っています。必要なら値の組を読み込んで送ってください")
                .fontWeight(.semibold)
            Spacer()
            Button("見た") { link.acknowledgeReboot() }
        }
        .padding(10)
        .background(Color.orange.opacity(0.18), in: RoundedRectangle(cornerRadius: 8))
    }

    /// いま書き換えてある値が、まさにその値で拒否された項目
    private func rejectedTexts() -> [String] {
        ParamTable.all.compactMap { def in
            guard let w = entries[def.id]?.lastWrite, isRejected(w), edits.parsed(def.id) == w.requested,
                  entries[def.id]?.pending != true else { return nil }
            return "\(def.label) \(def.format(w.requested))（\(w.text)）"
        }
    }

    private func isRejected(_ w: ParamWriteResult) -> Bool {
        !w.accepted && (w.resultCode != nil || (w.message != nil && w.message != "送信待ち"))
    }

    // MARK: - 表

    private var pidSection: some View {
        VStack(alignment: .leading, spacing: 10) {
            Text(ParamGroup.pid.title).font(.title3.weight(.semibold))
            HStack(alignment: .top, spacing: 40) {
                pidGrid(rate: false, title: "外側（角度 → 角速度の目標）")
                pidGrid(rate: true, title: "内側（角速度 → 推力）")
            }
            Text("条件：すべて 0 以上、I の上限 ≤ 出力の上限。上限の単位は外側 rad/s、内側 g（1 モーターあたり）。D のフィルタは Hz")
                .font(.caption)
                .foregroundStyle(.secondary)
            Grid(alignment: .leading, horizontalSpacing: 14, verticalSpacing: 6) {
                ForEach(ParamTable.items(in: .pid).filter { $0.id == 38 }) { def in
                    itemRow(def)
                }
            }
        }
    }

    private func pidGrid(rate: Bool, title: String) -> some View {
        VStack(alignment: .leading, spacing: 6) {
            Text(title).font(.headline)
            Grid(alignment: .leading, horizontalSpacing: 10, verticalSpacing: 6) {
                GridRow {
                    Text("")
                    ForEach(0..<3, id: \.self) { axis in
                        Text(ParamTable.axisLabels[axis]).font(.subheadline.weight(.semibold))
                    }
                }
                ForEach(0..<6, id: \.self) { term in
                    GridRow {
                        Text(ParamTable.pidTermLabels[term])
                        ForEach(0..<3, id: \.self) { axis in
                            field(ParamTable.pidID(rate: rate, axis: axis, term: term))
                        }
                    }
                }
            }
        }
    }

    private func groupSection(_ group: ParamGroup) -> some View {
        VStack(alignment: .leading, spacing: 8) {
            Text(group.title).font(.title3.weight(.semibold))
            Grid(alignment: .leading, horizontalSpacing: 14, verticalSpacing: 6) {
                ForEach(ParamTable.items(in: group)) { def in
                    itemRow(def)
                }
            }
        }
    }

    private func itemRow(_ def: ParamDef) -> some View {
        GridRow {
            VStack(alignment: .leading, spacing: 1) {
                Text(def.label)
                Text("\(def.key)（\(def.id)）")
                    .font(.caption)
                    .foregroundStyle(.secondary)
            }
            field(def.id)
            Text(unitText(def)).foregroundStyle(.secondary)
            Text("既定 \(def.format(def.defaultValue))")
                .font(.caption)
                .foregroundStyle(.secondary)
            Text(def.rule)
                .font(.caption)
                .foregroundStyle(.secondary)
        }
    }

    /// 単位。rad の項目は度に直した値も添える（機体とログは rad のまま）。
    private func unitText(_ def: ParamDef) -> String {
        guard def.unit == "rad" else { return def.unit }
        let v = edits.parsed(def.id) ?? entries[def.id]?.value
        guard let v else { return "rad" }
        return String(format: "rad（≈ %.1f°）", Double(v) * 180 / .pi)
    }

    // MARK: - 1 つの欄

    private func field(_ id: UInt16) -> some View {
        let entry = entries[id]
        let current = entry?.value
        let binding = Binding<String>(
            get: { edits.text(for: id, current: current) },
            set: { edits.setText($0, for: id, current: current) }
        )
        let changed = edits.isChanged(id, current: current)
        let bad = edits.isInvalid(id)
        return HStack(spacing: 4) {
            TextField(current == nil ? "?" : "", text: binding)
                .textFieldStyle(.plain)
                .monospacedDigit()
                .padding(.horizontal, 6)
                .padding(.vertical, 3)
                .frame(width: 86)
                .background(
                    RoundedRectangle(cornerRadius: 5)
                        .fill(changed ? Color.yellow.opacity(0.45) : Color.secondary.opacity(0.10))
                )
                .overlay(
                    RoundedRectangle(cornerRadius: 5)
                        .stroke(bad ? Color.red : Color.clear, lineWidth: 2)
                )
                .disabled(!canChange)
            mark(id, entry, changed: changed)
                .frame(width: 16)
        }
        .help(helpText(id, entry))
    }

    @ViewBuilder
    private func mark(_ id: UInt16, _ e: ParamEntry?, changed: Bool) -> some View {
        if e?.pending == true {
            ProgressView().controlSize(.mini)
        } else if let w = e?.lastWrite, isRejected(w), changed, edits.parsed(id) == w.requested {
            Image(systemName: "xmark.octagon.fill").foregroundStyle(.red)
        } else if e?.readError != nil {
            Image(systemName: "questionmark.circle").foregroundStyle(.orange)
        } else if let w = e?.lastWrite, w.accepted, !changed {
            Image(systemName: "checkmark.circle.fill").foregroundStyle(.green)
        } else {
            Color.clear
        }
    }

    private func helpText(_ id: UInt16, _ e: ParamEntry?) -> String {
        guard let def = ParamTable.byID[id] else { return "" }
        var lines = ["\(def.label)", "\(def.key)（ID \(def.id)）"]
        lines.append("機体の値：" + (e?.value.map { def.format($0) } ?? "読めていません"))
        lines.append("既定：\(def.format(def.defaultValue))　条件：\(def.rule)")
        if let err = e?.readError { lines.append("読み出し：\(err)") }
        if let w = e?.lastWrite { lines.append("最後の変更：\(def.format(w.requested)) → \(w.text)") }
        return lines.joined(separator: "\n")
    }

    // MARK: - 操作

    private func send() {
        let writes = edits.writes(entries)
        guard !writes.isEmpty else { return }
        link.writeParams(writes)
        edits.markSent(writes, entries: entries)
        notice = "\(writes.count) 件を送りました"
    }

    private static func setsDirectory() -> URL {
        let dir = FileManager.default.homeDirectoryForCurrentUser
            .appendingPathComponent("Documents/drone_params", isDirectory: true)
        try? FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
        return dir
    }

    private func saveSet() {
        let f = DateFormatter()
        f.locale = Locale(identifier: "en_US_POSIX")
        f.dateFormat = "yyyyMMdd-HHmm"
        let panel = NSSavePanel()
        panel.allowedContentTypes = [.json]
        panel.directoryURL = Self.setsDirectory()
        panel.nameFieldStringValue = "params-\(f.string(from: Date())).json"
        panel.message = "書き換えた値（書き換えていない項目は機体の今の値）を保存します"
        guard panel.runModal() == .OK, let url = panel.url else { return }
        let name = url.deletingPathExtension().lastPathComponent
        let (set, missing) = edits.snapshot(name: name, entries: entries)
        do {
            try set.encoded().write(to: url, options: .atomic)
            notice = "「\(name)」に \(set.items.count) 件を保存しました"
                + (missing > 0 ? "（値が分からない \(missing) 件は入れていません）" : "")
        } catch {
            notice = "保存できません（\(error.localizedDescription)）"
        }
    }

    private func loadSet() {
        let panel = NSOpenPanel()
        panel.allowedContentTypes = [.json]
        panel.directoryURL = Self.setsDirectory()
        panel.allowsMultipleSelection = false
        panel.message = "読み込んだ値は欄に入るだけです。確かめてから「変更を送る」を押してください"
        guard panel.runModal() == .OK, let url = panel.url else { return }
        do {
            let set = try ParamSet.decode(Data(contentsOf: url))
            guard set.format == "d1params" else {
                notice = "値の組のファイルではありません（\(url.lastPathComponent)）"
                return
            }
            let result = edits.load(set, entries: entries)
            var text = "「\(set.name)」を読み込みました。機体と違う \(result.changed) 件に色をつけました。確かめてから「変更を送る」を押してください"
            if !result.skipped.isEmpty {
                text += "。表に無いので使わなかった項目：" + result.skipped.joined(separator: "、")
            }
            notice = text
        } catch {
            notice = "読み込めません（\(error.localizedDescription)）"
        }
    }
}
