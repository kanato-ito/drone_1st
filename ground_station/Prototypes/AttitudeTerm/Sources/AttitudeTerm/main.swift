// 試作：姿勢計1枚をターミナルの中で動かし、なめらかさ・遅れ・CPU の負荷を測る。
//
//   .build/release/AttitudeTerm [--fps 30] [--medium png|shm] [--seconds 20] [--report ファイル]
//
// キー：q 終わる、m 渡し方の切り替え、+ / - 速さ、空白 一時停止
import AppKit
import Foundation

struct Options {
    var fps = 30
    var medium = Medium.shm
    var seconds: Double?
    var report: String?

    init(_ arguments: [String]) {
        var i = 0
        while i < arguments.count {
            let value = i + 1 < arguments.count ? arguments[i + 1] : ""
            switch arguments[i] {
            case "--fps": fps = min(max(Int(value) ?? fps, 1), 120)
            case "--medium":
                guard let m = Medium(rawValue: value) else { Self.usage() }
                medium = m
            case "--seconds": seconds = Double(value)
            case "--report": report = value
            default: Self.usage()
            }
            i += 2
        }
    }

    static func usage() -> Never {
        print("Usage: AttitudeTerm [--fps 30] [--medium png|shm] [--seconds 20] [--report FILE]")
        exit(2)
    }
}

@MainActor
final class Demo {
    private let terminal = Terminal()
    private var options: Options
    private var stats = Stats()
    private var sources: [DispatchSourceProtocol] = []
    private var timer: DispatchSourceTimer?

    private var supported = false
    private var paused = false
    private var clock = 0.0
    private var lastTick = 0.0
    private var lastShown = 0.0
    private var started = 0.0
    private var cpuAtStart = 0.0
    private var sizeAtLastDraw = (columns: 0, rows: 0)

    /// 2つの id を交互に使う。新しい画像を出してから古いほうを消すので、間が空かない
    private var nextID: UInt32 = 1
    private var waiting: (id: UInt32, since: Double)?

    private let imageTop = 11
    private let imageLeft = 3

    init(_ options: Options) {
        self.options = options
    }

    func start() {
        guard terminal.enter() else {
            print("ターミナルの中で動かしてください")
            exit(1)
        }
        for s in [SIGINT, SIGTERM, SIGHUP] {
            signal(s, SIG_IGN)
            let source = DispatchSource.makeSignalSource(signal: s, queue: .main)
            source.setEventHandler { MainActor.assumeIsolated { self.finish("終わりの合図を受けました") } }
            source.resume()
            sources.append(source)
        }
        let input = DispatchSource.makeReadSource(fileDescriptor: STDIN_FILENO, queue: .main)
        input.setEventHandler { MainActor.assumeIsolated { self.readInput() } }
        input.resume()
        sources.append(input)

        // 画像に対応しているかを聞く。続けて端末の種類も聞き、そちらだけ返れば非対応
        terminal.write("\u{1b}_Gi=99,s=1,v=1,a=q,t=d,f=24;AAAA\u{1b}\\\u{1b}[c")
        DispatchQueue.main.asyncAfter(deadline: .now() + 2) {
            MainActor.assumeIsolated {
                if !self.supported { self.finish("画像の問い合わせに返事がありません。Ghostty で試してください", code: 1) }
            }
        }
    }

    private func begin() {
        supported = true
        started = nowMs()
        lastTick = started
        cpuAtStart = Stats.cpuSeconds
        restartTimer()
    }

    private func restartTimer() {
        timer?.cancel()
        let t = DispatchSource.makeTimerSource(flags: .strict, queue: .main)
        t.schedule(deadline: .now(), repeating: 1.0 / Double(options.fps), leeway: .milliseconds(1))
        t.setEventHandler { MainActor.assumeIsolated { self.tick() } }
        t.resume()
        timer = t
        lastShown = 0
    }

    private func readInput() {
        guard let inputs = terminal.read() else {
            finish("入力が閉じました")
        }
        for input in inputs {
            switch input {
            case .graphics(let id, let message):
                if id == 99 {
                    if message == "OK" { begin() }
                } else {
                    received(id, message)
                }
            case .deviceAttributes:
                if !supported { finish("このターミナルは画像の表示に対応していません。Ghostty で試してください", code: 1) }
            case .key(let k):
                handle(k)
            }
        }
    }

    private func handle(_ key: UInt8) {
        switch key {
        case UInt8(ascii: "q"), 3: finish("Finished")
        case UInt8(ascii: " "): paused.toggle()
        case UInt8(ascii: "m"): reset { $0.medium = $0.medium == .png ? .shm : .png }
        case UInt8(ascii: "+"), UInt8(ascii: "="): reset { $0.fps = min($0.fps + 10, 120) }
        case UInt8(ascii: "-"): reset { $0.fps = max($0.fps - 10, 10) }
        default: break
        }
    }

    /// 条件を変えたら、測り直す。
    private func reset(_ change: (inout Options) -> Void) {
        change(&options)
        stats = Stats()
        started = nowMs()
        cpuAtStart = Stats.cpuSeconds
        restartTimer()
    }

    private func received(_ id: UInt32, _ message: String) {
        guard let w = waiting, w.id == id else { return }
        waiting = nil
        if message == "OK" {
            stats.reply.add(nowMs() - w.since)
        } else {
            stats.errors += 1
            stats.lastError = message
        }
    }

    private func tick() {
        let now = nowMs()
        if !paused { clock += (now - lastTick) / 1000 }
        lastTick = now
        if let seconds = options.seconds, now - started > seconds * 1000 { finish("Measurement finished") }

        // 端末が追いついていなければ、ためずに1回休む（1秒返事が無ければあきらめて次へ）
        if let w = waiting {
            if now - w.since < 1000 {
                stats.skipped += 1
                return
            }
            waiting = nil
            stats.errors += 1
            stats.lastError = "1秒たっても返事が無い"
            FrameImage.removeSharedMemory(w.id)
        }
        do {
            try draw(FakeAttitude(at: clock))
        } catch {
            stats.errors += 1
            stats.lastError = "\(error)"
        }
    }

    private func draw(_ attitude: FakeAttitude) throws {
        let size = Terminal.size
        let cell = size.cell ?? (8, 16)
        let aspect = InstrumentPanel.size.height / InstrumentPanel.size.width
        // 横 44 文字ぶん。縦の長さは絵の形に合わせる。縦が足りなければ小さくする
        var columns = min(44, max(size.columns - imageLeft - 34, 16))
        var rows = Int((Double(columns) * aspect * cell.width / cell.height).rounded())
        let maxRows = max(size.rows - imageTop - 4, 6)
        if rows > maxRows {
            rows = maxRows
            columns = Int((Double(rows) * cell.height / cell.width / aspect).rounded())
        }
        let pixels = min(max(Int(Double(columns) * cell.width), 64), 1200)

        let t0 = nowMs()
        let image = try FrameImage.render(attitude, pixels: pixels)
        let t1 = nowMs()
        let id = nextID
        let command = try FrameImage.command(image, id: id, columns: columns, rows: rows, medium: options.medium)
        let t2 = nowMs()

        // 1枚ぶんをまとめて見せる（同期更新）。文字と画像がずれない
        var out = Array("\u{1b}[?2026h".utf8)
        if sizeAtLastDraw != (size.columns, size.rows) {
            out += Array("\u{1b}[2J".utf8)
            sizeAtLastDraw = (size.columns, size.rows)
        }
        out += Array(Screen.text(attitude, options: options, stats: stats, pixels: pixels,
                                 panelLeft: imageLeft + columns + 4, top: imageTop, bottom: size.rows,
                                 elapsed: (nowMs() - started) / 1000, paused: paused).utf8)
        out += Array("\u{1b}[\(imageTop);\(imageLeft)H".utf8)
        out += command
        out += Array("\u{1b}_Ga=d,d=I,i=\(3 - id),q=2\u{1b}\\\u{1b}[?2026l".utf8)

        waiting = (id, nowMs())
        terminal.write(out)
        let t3 = nowMs()

        nextID = 3 - id
        stats.render.add(t1 - t0)
        stats.encode.add(t2 - t1)
        stats.write.add(t3 - t2)
        if lastShown > 0 { stats.interval.add(t3 - lastShown) }
        lastShown = t3
        stats.frames += 1
        stats.bytes += out.count
    }


    private func finish(_ reason: String, code: Int32 = 0) -> Never {
        let cpu = Stats.cpuSeconds - cpuAtStart
        let elapsed = (nowMs() - started) / 1000
        for id in [UInt32(1), 2] { FrameImage.removeSharedMemory(id) }
        terminal.leave()
        var lines = [reason]
        if stats.frames > 0 {
            lines += [
                "condition: \(options.medium.rawValue), target \(options.fps) fps, \(String(format: "%.1f", elapsed)) s",
                String(format: "actual   : %.1f fps (%d frames, %d skipped, %d errors) %@",
                       Double(stats.frames) / elapsed, stats.frames, stats.skipped, stats.errors, stats.lastError),
                "render   : \(stats.render.summary)",
                "encode   : \(stats.encode.summary)",
                "write    : \(stats.write.summary)",
                "reply    : \(stats.reply.summary)",
                "interval : \(stats.interval.summary)",
                String(format: "app CPU  : %.0f%% of one core, sent %.2f MB/s",
                       cpu / elapsed * 100, Double(stats.bytes) / 1e6 / elapsed),
            ]
        }
        let text = lines.joined(separator: "\n") + "\n"
        print(text, terminator: "")
        if let path = options.report { try? text.write(toFile: path, atomically: true, encoding: .utf8) }
        exit(code)
    }
}

// ImageRenderer を使うため。Dock には出さず、前にも出ない
NSApplication.shared.setActivationPolicy(.prohibited)
// Swift 5 モードでは、ここ（一番外側）がメインスレッド専用と見なされないので包む
let demo = MainActor.assumeIsolated {
    let demo = Demo(Options(Array(CommandLine.arguments.dropFirst())))
    demo.start()
    return demo
}
RunLoop.main.run()
