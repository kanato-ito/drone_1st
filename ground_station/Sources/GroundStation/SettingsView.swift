import SwiftUI
import GSShared

/// 設定のタブ：アプリそのものの設定（いまは機体の IP だけ）。
/// 機体のパラメータは「パラメータ」のタブ、ここはアプリ側の設定と分けておく。
struct SettingsView: View {
    @EnvironmentObject private var link: LinkModel
    @State private var hostText = ""
    @State private var hostError = false
    @State private var applied = false

    var body: some View {
        VStack(alignment: .leading, spacing: 14) {
            Text("機体").font(.title3.weight(.semibold))
            HStack(spacing: 10) {
                Text("IP アドレス")
                TextField("192.168.x.x", text: $hostText)
                    .textFieldStyle(.roundedBorder)
                    .monospacedDigit()
                    .frame(width: 180)
                    .onSubmit(apply)
                Button("適用", action: apply)
                Button("にせの機体（127.0.0.1）") {
                    hostText = "127.0.0.1"
                    apply()
                }
            }
            if hostError {
                Text("IP アドレスとして読めません（例：192.168.1.50）").foregroundStyle(.red)
            } else if applied {
                Text("適用しました").foregroundStyle(.secondary)
            }
            VStack(alignment: .leading, spacing: 4) {
                Text("ルーターで固定した機体の IP を入れます。空にして適用すると、機体へは何も送りません。")
                Text("操縦（UDP 47001）・ログ（UDP 47002）・パラメータ（TCP 47003）の相手が、すべてこの IP になります。")
                Text("今の値：" + (link.droneHost.isEmpty ? "未設定" : link.droneHost))
            }
            .font(.callout)
            .foregroundStyle(.secondary)

            Divider()
            Text("記録").font(.title3.weight(.semibold))
            VStack(alignment: .leading, spacing: 4) {
                Text("上の帯の「記録開始」（⌘R）から「記録停止」までが、~/Documents/drone_logs の1つのファイルになります。")
                if let r = link.status?.recording, let path = r.file {
                    Text((r.active ? "記録中：" : "最後の記録：") + path).textSelection(.enabled)
                }
            }
            .font(.callout)
            .foregroundStyle(.secondary)
            Spacer()
        }
        .padding(20)
        .frame(maxWidth: .infinity, alignment: .leading)
        .onAppear { hostText = link.droneHost }
    }

    private func apply() {
        hostError = !link.setDroneHost(hostText)
        applied = !hostError
    }
}
