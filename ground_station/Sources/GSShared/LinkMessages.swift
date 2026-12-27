import Foundation

/// 通信係 → 画面：その周期の状態。50Hz で送る（`UIMessage.status` に入れる）。
public struct LinkStatus: Codable, Sendable, Equatable {
    /// 通信係の中の通し番号（画面が抜けを数える用）
    public var seq: UInt32 = 0
    /// 通信係が起動してからの秒数
    public var uptime: Double = 0
    public var controllerConnected = false
    public var controllerName: String?
    /// コントローラーが切れた回数（起動してから）
    public var controllerDisconnects: UInt32 = 0
    public var pad = GamepadSnapshot()
    /// 画面の「決定」として渡した A（`AButtonRouter`）。これが立つ間、操縦には A を渡していない
    public var screenButtonA = false
    /// 機体へ送る指令。コントローラーが切れている間は nil（送らない）
    public var command: ControlCommand?
    public var estopLatched = false
    /// 50Hz の周期が予定からどれだけ遅れたか（直近の最大）[ms]
    public var maxTickLateMs: Double = 0
    /// 機体とのやり取り
    public var drone = DroneLinkStatus()
    /// 飛行の記録の様子
    public var recording = RecordingStatus()

    public init() {}
}

/// 飛行の記録（.d1log）の様子。
public struct RecordingStatus: Codable, Sendable, Equatable {
    public var active: Bool
    /// 記録中のファイル。止めたあとは最後に記録したファイル（まだ無ければ nil）
    public var file: String?
    /// 記録を始めてからの秒数（止めたあとは、その記録の長さ）
    public var seconds: Double
    /// ファイルに書いた大きさ [バイト]
    public var bytes: UInt64
    /// 始められなかった・途中で書けなくなった理由
    public var error: String?

    public init(active: Bool = false, file: String? = nil, seconds: Double = 0, bytes: UInt64 = 0, error: String? = nil) {
        self.active = active
        self.file = file
        self.seconds = seconds
        self.bytes = bytes
        self.error = error
    }
}

/// 機体とのやり取りの様子（通信係が数える）。
public struct DroneLinkStatus: Codable, Sendable, Equatable {
    /// 送り先の機体の IP（未設定なら nil）
    public var host: String?
    /// いま送っているもの
    public var sending: Sending = .nothing
    /// 機体へ送った操縦パケットの数
    public var controlSent: UInt64 = 0
    /// 正しく受け取ったログパケットの数
    public var logPackets: UInt64 = 0
    /// 受け取ったレコードの数
    public var records: UInt64 = 0
    /// 目印・版・CRC・長さが合わずに捨てたパケットの数
    public var badPackets: UInt64 = 0
    /// レコードの通し番号の飛びから数えた、届かなかったレコードの数（Wi-Fi で落ちた分と機体が捨てた分の合計）
    public var missingRecords: UInt64 = 0
    /// すでに受けた番号だけのパケット（同じものが2回届いた・入れ違い）の数。捨てて数えるだけ
    public var duplicatePackets: UInt64 = 0
    /// 最後にログを受け取ってからの時間 [秒]（受け取っていなければ nil）
    public var lastLogAge: Double?
    /// 最後に受け取ったレコード
    public var latest: LogRecord?

    public enum Sending: String, Codable, Sendable {
        case nothing
        case control
        case watch
    }

    public init() {}
}

/// 画面 → 通信係：指示。
public enum LinkRequest: Codable, Sendable, Equatable {
    /// 通信係を終わらせる（画面を閉じたとき）
    case shutdown
    /// 非常停止の旗を下ろす
    case clearEstop
    /// A を画面の「決定」に使うか（Params を開いている間）。画面は変わったときと 0.1 秒ごとに送る。
    /// 「使う」が途切れたら、「使わない」が届くまで A はどちらにも効かない。
    /// 一度も送らない画面なら、A はいつも操縦（アーム）のまま
    case useAForScreen(Bool)
    /// 機体の IP を設定する（空文字なら送らない）
    case setDroneHost(String)
    /// 機体のパラメータを読む（空なら全部）
    case readParams([UInt16])
    /// 機体のパラメータを変える（まとめて送る。機体は飛行指示待機のときだけ受け付ける）
    case writeParams([ParamWrite])
    /// 「機体が再起動して既定値に戻った」の知らせを見た
    case acknowledgeReboot
    /// 飛行の記録を始める（新しいファイルを作る）
    case startRecording
    /// 飛行の記録を止める
    case stopRecording
    /// この番号（pid）の画面が終わったら、通信係も終わる。画面が突然落ちても通信係が残らないようにするため。
    /// 画面は起動したときと1秒ごとに送る（何度届いても同じ）。送らない画面なら、今までどおり動き続ける
    case exitWithScreen(pid: Int32)
}

/// 通信係 → 画面：送るものの入れ物。操縦の状態は 50Hz、パラメータは変わったときと 0.5 秒ごと。
public enum UIMessage: Codable, Sendable {
    case status(LinkStatus)
    case params(ParamStatus)
}

public struct ParamWrite: Codable, Sendable, Equatable {
    public var id: UInt16
    public var value: Float

    public init(id: UInt16, value: Float) {
        self.id = id
        self.value = value
    }
}

/// 設定 TCP の様子と、パラメータごとの機体の値（通信係が持つ）。
public struct ParamStatus: Codable, Sendable, Equatable {
    public enum Connection: Codable, Sendable, Equatable {
        /// 機体の IP が未設定
        case noHost
        case connecting
        case connected
        /// つながらない・切れた（理由）。少し待って試し直す
        case failed(String)
    }

    public var connection: Connection = .noHost
    /// 設定の相手（機体の IP）
    public var host: String?
    /// パラメータごとの様子（ID → 様子）。まだ読めていない項目は無い
    public var entries: [UInt16: ParamEntry] = [:]
    /// 機体が再起動した（パラメータが既定値に戻った）。画面で「見た」を押すまで立てておく
    public var droneRebooted = false
    /// 返事待ちの要求の数
    public var inFlight = 0
    /// 送る順番を待っている要求の数
    public var queued = 0

    public init() {}
}

public struct ParamEntry: Codable, Sendable, Equatable {
    /// 機体の今の値（返事で知ったもの）。読めていなければ nil
    public var value: Float?
    /// 返事待ち
    public var pending = false
    /// 読めなかった理由
    public var readError: String?
    /// 最後に送った変更とその結果
    public var lastWrite: ParamWriteResult?

    public init() {}
}

public struct ParamWriteResult: Codable, Sendable, Equatable {
    /// 送った値
    public var requested: Float
    /// 機体の返事（ParamWire.Result の番号）。返事が無ければ nil
    public var resultCode: UInt8?
    /// 返事が無いときの説明（「送信待ち」「返事がありません」など）
    public var message: String?
    /// 通信係が変更を受けるたびに 1 ずつ増やす番号（画面が「自分の送った分の返事か」を見分ける）
    public var serial: UInt32

    public init(requested: Float, resultCode: UInt8? = nil, message: String? = nil, serial: UInt32) {
        self.requested = requested
        self.resultCode = resultCode
        self.message = message
        self.serial = serial
    }

    public var accepted: Bool { resultCode == ParamWire.Result.accepted.rawValue }

    public var text: String {
        if let code = resultCode { return ParamWire.resultText(code) }
        return message ?? ""
    }
}

public enum LinkCoding {
    public static func encode<T: Encodable>(_ value: T) -> Data? {
        try? JSONEncoder().encode(value)
    }

    public static func decode<T: Decodable>(_ type: T.Type, from data: Data) -> T? {
        try? JSONDecoder().decode(type, from: data)
    }
}
