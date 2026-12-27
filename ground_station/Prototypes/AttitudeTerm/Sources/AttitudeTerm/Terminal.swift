import Darwin
import Foundation

/// 端末（標準入出力）の切り替えと、書き込み・読み取り。
@MainActor
final class Terminal {
    struct Size {
        var columns: Int
        var rows: Int
        /// 1文字ぶんの大きさ [画素]。端末が教えてくれなければ nil
        var cell: (width: Double, height: Double)?
    }

    enum Input {
        case key(UInt8)
        /// 画像の命令への返事（id と "OK" か誤りの文）
        case graphics(id: UInt32, message: String)
        /// 端末の種類の返事（DA1）。画像の返事より先に来たら、画像に対応していない
        case deviceAttributes
    }

    private var original = termios()
    private var active = false
    private var pending: [UInt8] = []

    static var size: Size {
        var w = winsize()
        guard ioctl(STDOUT_FILENO, TIOCGWINSZ, &w) == 0, w.ws_col > 0, w.ws_row > 0 else {
            return Size(columns: 80, rows: 24, cell: nil)
        }
        let cell: (Double, Double)? = w.ws_xpixel > 0 && w.ws_ypixel > 0
            ? (Double(w.ws_xpixel) / Double(w.ws_col), Double(w.ws_ypixel) / Double(w.ws_row))
            : nil
        return Size(columns: Int(w.ws_col), rows: Int(w.ws_row), cell: cell)
    }

    /// 1文字ずつ読む形にし、別画面に切り替えてカーソルを隠す。
    func enter() -> Bool {
        guard isatty(STDIN_FILENO) == 1, isatty(STDOUT_FILENO) == 1,
              tcgetattr(STDIN_FILENO, &original) == 0 else { return false }
        var raw = original
        cfmakeraw(&raw)
        guard tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0 else { return false }
        active = true
        write("\u{1b}[?1049h\u{1b}[?25l\u{1b}[2J")
        return true
    }

    /// 元の画面に戻す。何度呼んでもよい。
    func leave() {
        guard active else { return }
        active = false
        write("\u{1b}_Ga=d,d=A,q=2\u{1b}\\\u{1b}[0m\u{1b}[?25h\u{1b}[?1049l")
        tcsetattr(STDIN_FILENO, TCSAFLUSH, &original)
    }

    func write(_ text: String) {
        write(Array(text.utf8))
    }

    func write(_ bytes: [UInt8]) {
        bytes.withUnsafeBytes { buffer in
            var offset = 0
            while offset < buffer.count {
                let n = Darwin.write(STDOUT_FILENO, buffer.baseAddress! + offset, buffer.count - offset)
                if n > 0 {
                    offset += n
                } else if n < 0, errno == EINTR || errno == EAGAIN {
                    usleep(200)
                } else {
                    return // 端末が閉じた。終わりの処理は SIGHUP で行う
                }
            }
        }
    }

    /// 届いているぶんを読んで、キーと返事に分ける。端末が閉じていれば nil。
    func read() -> [Input]? {
        var buffer = [UInt8](repeating: 0, count: 4096)
        let n = Darwin.read(STDIN_FILENO, &buffer, buffer.count)
        if n == 0 { return nil }
        if n < 0 { return errno == EINTR || errno == EAGAIN ? [] : nil }
        pending.append(contentsOf: buffer[0..<n])
        return parse()
    }

    private func parse() -> [Input] {
        var result: [Input] = []
        var i = 0
        while i < pending.count {
            guard pending[i] == 0x1b else {
                result.append(.key(pending[i]))
                i += 1
                continue
            }
            guard i + 1 < pending.count else { break }
            if pending[i + 1] == UInt8(ascii: "_") {
                // ESC _ G … ESC \
                guard let end = terminator(from: i + 2) else { break }
                if let reply = graphicsReply(pending[(i + 2)..<end]) { result.append(reply) }
                i = end + 2
            } else if pending[i + 1] == UInt8(ascii: "[") {
                guard let end = pending[(i + 2)...].firstIndex(where: { (0x40...0x7e).contains($0) }) else { break }
                if pending[end] == UInt8(ascii: "c") { result.append(.deviceAttributes) }
                i = end + 1
            } else {
                i += 2
            }
        }
        pending.removeFirst(i)
        return result
    }

    private func terminator(from start: Int) -> Int? {
        var i = start
        while i + 1 < pending.count {
            if pending[i] == 0x1b, pending[i + 1] == UInt8(ascii: "\\") { return i }
            i += 1
        }
        return nil
    }

    private func graphicsReply(_ bytes: ArraySlice<UInt8>) -> Input? {
        let text = String(decoding: bytes, as: UTF8.self)
        guard text.hasPrefix("G"), let semicolon = text.firstIndex(of: ";") else { return nil }
        for pair in text[text.index(after: text.startIndex)..<semicolon].split(separator: ",") where pair.hasPrefix("i=") {
            if let id = UInt32(pair.dropFirst(2)) {
                return .graphics(id: id, message: String(text[text.index(after: semicolon)...]))
            }
        }
        return nil
    }
}
