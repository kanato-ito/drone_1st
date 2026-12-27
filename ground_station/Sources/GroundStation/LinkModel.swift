import Foundation
import GSShared

/// 通信係からの状態を受け取り、画面に渡す。通信係の起動と終了もここで行う。
@MainActor
final class LinkModel: ObservableObject {
    @Published private(set) var status: LinkStatus?
    /// 最後に状態を受け取ってからの時間 [秒]（受け取っていなければ nil）
    @Published private(set) var statusAge: Double?
    /// 通信係の通し番号の飛びから数えた、取りこぼした状態の数
    @Published private(set) var missedStatus: UInt64 = 0
    @Published private(set) var helperMessage = "通信係を起動しています…"
    /// 機体の IP（ルーターで固定したもの）。にせの機体なら 127.0.0.1
    @Published private(set) var droneHost: String
    /// 設定 TCP の様子とパラメータ（通信係の設定係から）
    @Published private(set) var params: ParamStatus?

    private static let droneHostKey = "droneHost"

    private var lastReceived: Date?
    private var helperProcess: Process?
    private var ageTimer: Timer?
    private let requestSocket = try? UDPSocket(bindPort: nil)

    init() {
        droneHost = UserDefaults.standard.string(forKey: Self.droneHostKey) ?? "127.0.0.1"
    }

    /// 機体の IP を変える。正しい IPv4 表記でなければ false。空文字は「送らない」。
    @discardableResult
    func setDroneHost(_ host: String) -> Bool {
        let trimmed = host.trimmingCharacters(in: .whitespaces)
        guard trimmed.isEmpty || UDPSocket.isValidIPv4(trimmed) else { return false }
        droneHost = trimmed
        UserDefaults.standard.set(trimmed, forKey: Self.droneHostKey)
        send(.setDroneHost(trimmed))
        return true
    }

    func start() {
        startReceiver()
        launchHelper()
        ageTimer = Timer.scheduledTimer(withTimeInterval: 0.1, repeats: true) { [weak self] _ in
            Task { @MainActor in self?.refreshAge() }
        }
    }

    /// 画面を閉じるとき。通信係も終わらせる（機体は送信が止まると通信途絶で降下に入る）。
    func stop() {
        send(.shutdown)
        if let p = helperProcess, p.isRunning {
            // 指示が届かなかったときのために、少し待ってから止める
            Thread.sleep(forTimeInterval: 0.2)
            if p.isRunning { p.terminate() }
        }
    }

    func clearEstop() {
        send(.clearEstop)
    }

    /// 機体のパラメータを読み直す（空なら全部）。
    func readParams(_ ids: [UInt16] = []) {
        send(.readParams(ids))
    }

    func writeParams(_ writes: [ParamWrite]) {
        guard !writes.isEmpty else { return }
        send(.writeParams(writes))
    }

    func acknowledgeReboot() {
        send(.acknowledgeReboot)
    }

    func startRecording() {
        send(.startRecording)
    }

    func stopRecording() {
        send(.stopRecording)
    }

    /// 機体が飛行指示待機で、ログが新しい（パラメータを変えてよい）とき true。
    var droneInStandby: Bool {
        guard let d = status?.drone, let r = d.latest, let age = d.lastLogAge, age < 1 else { return false }
        return r.state == 2
    }

    private func send(_ request: LinkRequest) {
        guard let data = LinkCoding.encode(request) else { return }
        requestSocket?.send(data, toPort: LinkPorts.helperCommand)
    }

    private func refreshAge() {
        statusAge = lastReceived.map { Date().timeIntervalSince($0) }
        // 通信係が（起動し直すなどで）別の IP を持っていたら、こちらの設定を送り直す
        if let s = status, (s.drone.host ?? "") != droneHost {
            send(.setDroneHost(droneHost))
        }
    }

    private func receive(_ newStatus: LinkStatus) {
        if let old = status, newStatus.seq > old.seq &+ 1 {
            missedStatus += UInt64(newStatus.seq - old.seq - 1)
        }
        status = newStatus
        lastReceived = Date()
        statusAge = 0
    }

    private func receiveParams(_ p: ParamStatus) {
        if params != p { params = p }
    }

    /// 受信は専用スレッドで待ち、受け取ったら画面のスレッドへ渡す。
    private func startReceiver() {
        let socket: UDPSocket
        do {
            socket = try UDPSocket(bindPort: LinkPorts.uiStatus)
        } catch {
            helperMessage = "状態を受け取るポートを開けません（\(error)）。画面がもう1つ開いていませんか"
            return
        }
        let thread = Thread { [weak self] in
            while true {
                guard let data = socket.receive(),
                      let message = LinkCoding.decode(UIMessage.self, from: data) else { continue }
                switch message {
                case .status(let s):
                    Task { @MainActor in self?.receive(s) }
                case .params(let p):
                    Task { @MainActor in self?.receiveParams(p) }
                }
            }
        }
        thread.name = "groundstation.status"
        thread.start()
    }

    /// 通信係は画面と同じフォルダにある実行ファイル GSLink。
    /// すでに動いていれば、新しく起動したほうはすぐ終わり、動いているほうにつながる。
    private func launchHelper() {
        guard let exe = Bundle.main.executableURL else { return }
        let helperURL = exe.deletingLastPathComponent().appendingPathComponent("GSLink")
        guard FileManager.default.isExecutableFile(atPath: helperURL.path) else {
            helperMessage = "通信係（\(helperURL.path)）が見つかりません。swift build でまとめてビルドしてください"
            return
        }
        let p = Process()
        p.executableURL = helperURL
        do {
            try p.run()
            helperProcess = p
            helperMessage = "通信係を起動しました"
        } catch {
            helperMessage = "通信係を起動できません（\(error.localizedDescription)）"
        }
    }
}
