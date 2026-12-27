import Foundation

/// 飛行の記録の開始と停止を受け持つ。始めるまではファイルを作らず、止めている間に来たものは捨てる。
///
/// 1回の開始から停止までが1つのファイルになる。`append`・`event`・`status` はどのスレッドから呼んでもよい。
/// `start`・`stop` は1つのスレッド（通信係では、画面の指示を待つスレッド）から呼ぶ。
public final class FlightLogRecorder: @unchecked Sendable {
    public let directory: URL

    private let lock = NSLock()
    private var writer: FlightLogWriter?
    private var startedAt: Date?
    private var last = RecordingStatus()

    public init(directory: URL) {
        self.directory = directory
    }

    /// 新しいファイルで記録を始める。すでに記録中なら何もしない。
    /// 始めたら true。ファイルを作れなければ false（理由は `status().error`）。
    @discardableResult
    public func start(now: Date = Date()) -> Bool {
        guard lock.withLock({ writer == nil }) else { return false }
        do {
            let w = try FlightLogWriter(directory: directory, now: now)
            w.event("記録を開始", at: now)
            lock.withLock {
                writer = w
                startedAt = now
                last = RecordingStatus(active: true, file: w.url.path)
            }
            return true
        } catch {
            let reason = error.localizedDescription
            lock.withLock { last = RecordingStatus(error: "記録のファイルを作れません（\(reason)）") }
            return false
        }
    }

    /// 記録を止め、残りを書いてファイルを閉じる。止めたファイルのパスを返す（記録中でなければ nil）。
    @discardableResult
    public func stop(reason: String, now: Date = Date()) -> String? {
        let stopped: FlightLogWriter? = lock.withLock {
            guard let w = writer else { return nil }
            w.event("記録を停止（\(reason)）", at: now)
            last.seconds = max(0, now.timeIntervalSince(startedAt ?? now))
            last.active = false
            writer = nil
            startedAt = nil
            return w
        }
        guard let w = stopped else { return nil }
        w.close() // ディスクを待つので、ロックの外で行う
        lock.withLock {
            last.bytes = w.bytesWritten
            last.error = w.failure.map(Self.writeError)
        }
        return w.url.path
    }

    public func append(_ entry: FlightLogWriter.Entry, _ payload: Data) {
        lock.withLock { writer?.append(entry, payload) }
    }

    public func event(_ text: String) {
        lock.withLock { writer?.event(text) }
    }

    /// いまの様子。書けなくなっていたら、ここで記録を止めて理由を残す。
    public func status(now: Date = Date()) -> RecordingStatus {
        lock.withLock {
            guard let w = writer else { return last }
            last.seconds = max(0, now.timeIntervalSince(startedAt ?? now))
            last.bytes = w.bytesWritten
            if let failure = w.failure {
                last.active = false
                last.error = Self.writeError(failure)
                writer = nil
                startedAt = nil
            }
            return last
        }
    }

    private static func writeError(_ reason: String) -> String {
        "記録を書けなくなったので止めました（\(reason)）"
    }
}
