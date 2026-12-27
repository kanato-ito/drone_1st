import Foundation

/// 通信係が送ったもの・受けたもの・出来事を、時刻つきで1つのファイルに残す（設計メモ6章）。
///
/// 形式（リトルエンディアン）：
/// - 先頭 8 バイト：`D1LOG` + 0x00 + 版 u8(=1) + 予備 u8
/// - 以後くり返し：時刻 u64（Unix 時刻 [ns]）・種類 u8・長さ u16・中身
///   - 種類 1：機体へ送ったパケット（操縦・見ているだけ。線の上のバイト列そのまま）
///   - 種類 2：機体から受けたログパケット（同上。壊れていたものも残す）
///   - 種類 3：出来事（UTF-8 の文。コントローラーの切断など）
///   - 種類 4：機体へ送った設定 TCP のフレーム（長さ u16 から。パラメータの読み書き）
///   - 種類 5：機体から受けた設定 TCP の返信フレーム（同上）
///
/// 知らない種類は長さを見て読み飛ばせる（種類を足しても版は変えない）。
///
/// 書き込みは専用のキューで行い、ディスクが遅くても 50Hz の周期を止めない。
/// 書けなくなったら（ディスクの空きが無いなど）そこで書くのをやめ、理由を `failure` に残す。通信係は止めない。
///
/// 1つの記録（開始から停止まで）で1つ作る。開始・停止は `FlightLogRecorder` が受け持つ。
public final class FlightLogWriter: @unchecked Sendable {
    public enum Entry: UInt8, Sendable {
        case sent = 1
        case received = 2
        case event = 3
        case tcpSent = 4
        case tcpReceived = 5
    }

    public static let fileHeader: [UInt8] = Array("D1LOG".utf8) + [0, 1, 0]

    public let url: URL
    private let handle: FileHandle
    private let queue = DispatchQueue(label: "gslink.flightlog", qos: .utility)
    private var buffer = Data()
    private var flushTimer: DispatchSourceTimer?
    private var closed = false

    private let statsLock = NSLock()
    private var _bytes: UInt64 = 0
    private var _failure: String?

    /// ファイルに書いた大きさ [バイト]
    public var bytesWritten: UInt64 { statsLock.withLock { _bytes } }
    /// 書けなくなった理由（書けていれば nil）
    public var failure: String? { statsLock.withLock { _failure } }

    /// `directory` の中に、記録を始めた時刻の名前でファイルを作る。
    /// 同じ秒に作ったファイルがもうあれば、上書きせずに -2、-3… をつける。
    public init(directory: URL, now: Date = Date()) throws {
        try FileManager.default.createDirectory(at: directory, withIntermediateDirectories: true)
        let f = DateFormatter()
        f.locale = Locale(identifier: "en_US_POSIX")
        f.dateFormat = "yyyyMMdd-HHmmss"
        let name = f.string(from: now)
        var candidate = directory.appendingPathComponent("\(name).d1log")
        var n = 2
        while FileManager.default.fileExists(atPath: candidate.path) {
            candidate = directory.appendingPathComponent("\(name)-\(n).d1log")
            n += 1
        }
        url = candidate
        try Data(Self.fileHeader).write(to: url, options: .withoutOverwriting)
        handle = try FileHandle(forWritingTo: url)
        try handle.seekToEnd()
        _bytes = UInt64(Self.fileHeader.count)

        // まとめて書く（0.5 秒ごと）。落ちても失うのは最後の 0.5 秒ぶんだけ
        let t = DispatchSource.makeTimerSource(queue: queue)
        t.schedule(deadline: .now() + 0.5, repeating: 0.5)
        t.setEventHandler { [weak self] in self?.flushOnQueue() }
        flushTimer = t
        t.resume()
    }

    deinit {
        flushTimer?.cancel()
    }

    public func append(_ entry: Entry, _ payload: Data, at time: Date = Date()) {
        // 秒の整数部と小数部を分けて ns にする。まとめて 1e9 倍すると、Double の刻み（いまの時刻だと 256ns）で丸まってしまう
        let t = max(0, time.timeIntervalSince1970)
        let whole = t.rounded(.down)
        let ns = UInt64(whole) * 1_000_000_000 + UInt64(((t - whole) * 1e9).rounded())
        queue.async {
            guard !self.closed, self.failure == nil else { return }
            var w = ByteWriter()
            withUnsafeBytes(of: ns.littleEndian) { w.append(contentsOf: $0) }
            w.u8(entry.rawValue)
            w.u16(UInt16(min(payload.count, Int(UInt16.max))))
            self.buffer.append(contentsOf: w.bytes)
            self.buffer.append(payload.prefix(Int(UInt16.max)))
        }
    }

    public func event(_ text: String, at time: Date = Date()) {
        append(.event, Data(text.utf8), at: time)
    }

    /// 残りを書いてファイルを閉じる。このあとの `append` は捨てる。
    public func close() {
        queue.sync {
            guard !closed else { return }
            flushOnQueue()
            closed = true
            flushTimer?.cancel()
            try? handle.close()
        }
    }

    /// 残りを書いて待つ。
    public func flush() {
        queue.sync { flushOnQueue() }
    }

    private func flushOnQueue() {
        guard !closed, !buffer.isEmpty else { return }
        do {
            try handle.write(contentsOf: buffer)
            let n = UInt64(buffer.count)
            statsLock.withLock { _bytes += n }
        } catch {
            let reason = error.localizedDescription
            statsLock.withLock { _failure = reason }
        }
        buffer.removeAll(keepingCapacity: true)
    }

    /// ファイルを読み戻す（試験と、あとで再生に使う）。
    public static func read(_ data: Data) -> [(time: UInt64, entry: UInt8, payload: Data)]? {
        let b = [UInt8](data)
        guard b.count >= fileHeader.count, Array(b[0..<fileHeader.count]) == fileHeader else { return nil }
        var i = fileHeader.count
        var out: [(UInt64, UInt8, Data)] = []
        while i + 11 <= b.count {
            let t = (0..<8).reduce(UInt64(0)) { $0 | (UInt64(b[i + $1]) << (8 * UInt64($1))) }
            let kind = b[i + 8]
            let len = Int(b[i + 9]) | (Int(b[i + 10]) << 8)
            i += 11
            guard i + len <= b.count else { break }
            out.append((t, kind, Data(b[i..<(i + len)])))
            i += len
        }
        return out
    }
}

extension ByteWriter {
    mutating func append<S: Sequence>(contentsOf s: S) where S.Element == UInt8 {
        for x in s { u8(x) }
    }
}
