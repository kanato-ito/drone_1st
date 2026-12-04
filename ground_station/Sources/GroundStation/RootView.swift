import SwiftUI
import GSShared

/// ウィンドウ全体：上の帯（いつも見える）と、操縦・パラメータのタブ。
struct RootView: View {
    var body: some View {
        VStack(spacing: 0) {
            StatusStrip()
                .padding(.horizontal, 16)
                .padding(.vertical, 8)
            Divider()
            TabView {
                ControlView()
                    .tabItem { Text("操縦") }
                ParamView()
                    .tabItem { Text("パラメータ") }
                SettingsView()
                    .tabItem { Text("設定") }
            }
            .padding(.top, 6)
        }
    }
}

/// どのタブを開いていても、状態・通信・非常停止の旗が目に入るようにする帯。
private struct StatusStrip: View {
    @EnvironmentObject private var link: LinkModel

    var body: some View {
        HStack(spacing: 18) {
            HStack(spacing: 6) {
                Circle().fill(linkColor).frame(width: 10, height: 10)
                Text("通信係")
            }
            droneState
            Text(controllerText)
                .foregroundStyle(link.status?.controllerConnected == true ? Color.primary : Color.orange)
            if let t = link.status?.command?.throttle {
                Text(String(format: "スロットル %.0f%%", t * 100)).monospacedDigit()
            }
            Text(settingText).foregroundStyle(.secondary)
            Spacer()
            if link.status?.estopLatched == true {
                Text("非常停止を送信中")
                    .font(.headline)
                    .padding(.horizontal, 10)
                    .padding(.vertical, 3)
                    .background(Color.red, in: Capsule())
                    .foregroundStyle(.white)
            }
        }
        .font(.callout)
    }

    private var linkColor: Color {
        guard let age = link.statusAge else { return .gray }
        return age < 0.2 ? .green : .red
    }

    @ViewBuilder
    private var droneState: some View {
        if let d = link.status?.drone, let r = d.latest, let age = d.lastLogAge, age < 1 {
            Text("機体：\(DroneText.state(r.state))")
                .fontWeight(.semibold)
                .foregroundStyle(stateColor(r.state))
        } else {
            Text("機体：ログなし").foregroundStyle(.orange)
        }
    }

    private func stateColor(_ s: UInt8) -> Color {
        switch s {
        case 3: return .green
        case 4: return .orange
        case 5: return .red
        default: return .primary
        }
    }

    private var controllerText: String {
        guard let s = link.status else { return "コントローラー：?" }
        return s.controllerConnected ? "コントローラー：あり" : "コントローラー：なし"
    }

    private var settingText: String {
        switch link.params?.connection {
        case .connected: return "設定：接続中"
        case .connecting: return "設定：接続しています"
        case .failed: return "設定：つながりません"
        case .noHost, nil: return "設定：IP 未設定"
        }
    }
}
