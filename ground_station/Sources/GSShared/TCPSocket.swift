import Foundation
#if canImport(Darwin)
import Darwin
#endif

/// 最小限の TCP（IPv4）。機体の設定 TCP（47003）とのやり取りに使う。
/// 読み書きは1つのスレッドから行う前提（通信係の設定係のスレッド、にせの機体の接続ごとのスレッド）。
public final class TCPConnection: @unchecked Sendable {
    public enum TCPError: Error, CustomStringConvertible, Equatable {
        case badAddress(String)
        case create(Int32)
        case connect(Int32)
        case timeout

        public var description: String {
            switch self {
            case .badAddress(let h): return "IP として読めません（\(h)）"
            case .create(let e): return "socket() に失敗（\(String(cString: strerror(e)))）"
            case .connect(let e): return String(cString: strerror(e))
            case .timeout: return "応答がありません（時間切れ）"
            }
        }
    }

    public enum ReadResult: Equatable {
        case data(Data)
        case timeout
        case closed
    }

    private let fd: Int32
    private let closeLock = NSLock()
    private var isClosed = false

    init(fd: Int32) {
        self.fd = fd
        Self.configure(fd)
    }

    deinit {
        close()
    }

    /// host:port へつなぐ。`timeout` 秒でつながらなければ `.timeout`。
    public static func connect(host: String, port: UInt16, timeout: TimeInterval) throws -> TCPConnection {
        var addr = sockaddr_in()
        addr.sin_len = UInt8(MemoryLayout<sockaddr_in>.size)
        addr.sin_family = sa_family_t(AF_INET)
        addr.sin_port = port.bigEndian
        guard inet_pton(AF_INET, host, &addr.sin_addr) == 1 else { throw TCPError.badAddress(host) }

        let fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP)
        guard fd >= 0 else { throw TCPError.create(errno) }

        // つなぐ間だけ「待たない」にして、時間切れを自分で決める
        let flags = fcntl(fd, F_GETFL, 0)
        _ = fcntl(fd, F_SETFL, flags | O_NONBLOCK)
        let result = withUnsafePointer(to: &addr) {
            $0.withMemoryRebound(to: sockaddr.self, capacity: 1) {
                Darwin.connect(fd, $0, socklen_t(MemoryLayout<sockaddr_in>.size))
            }
        }
        if result != 0 {
            let e = errno
            guard e == EINPROGRESS else {
                Darwin.close(fd)
                throw TCPError.connect(e)
            }
            var p = pollfd(fd: fd, events: Int16(POLLOUT), revents: 0)
            let n = poll(&p, 1, Int32(max(0, timeout) * 1000))
            guard n > 0 else {
                Darwin.close(fd)
                throw TCPError.timeout
            }
            var err: Int32 = 0
            var len = socklen_t(MemoryLayout<Int32>.size)
            getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &len)
            guard err == 0 else {
                Darwin.close(fd)
                throw TCPError.connect(err)
            }
        }
        _ = fcntl(fd, F_SETFL, flags)
        return TCPConnection(fd: fd)
    }

    /// 全部送るまで待つ。相手が切れていたら false。
    @discardableResult
    public func sendAll(_ data: Data) -> Bool {
        let bytes = [UInt8](data)
        var offset = 0
        while offset < bytes.count {
            let n = bytes.withUnsafeBytes { buf in
                Darwin.send(fd, buf.baseAddress! + offset, bytes.count - offset, 0)
            }
            if n < 0 {
                if errno == EINTR { continue }
                return false
            }
            offset += n
        }
        return true
    }

    /// 届いた分を返す。`timeout` 秒待っても何も来なければ `.timeout`、相手が閉じたら `.closed`。
    public func receive(timeout: TimeInterval) -> ReadResult {
        var p = pollfd(fd: fd, events: Int16(POLLIN), revents: 0)
        let ready = poll(&p, 1, Int32(max(0, timeout) * 1000))
        if ready == 0 { return .timeout }
        if ready < 0 { return errno == EINTR ? .timeout : .closed }
        var buffer = [UInt8](repeating: 0, count: 2048)
        let n = buffer.withUnsafeMutableBytes { recv(fd, $0.baseAddress, $0.count, 0) }
        if n > 0 { return .data(Data(buffer[0..<n])) }
        if n < 0, errno == EINTR || errno == EAGAIN { return .timeout }
        return .closed
    }

    public func close() {
        closeLock.lock()
        defer { closeLock.unlock() }
        guard !isClosed else { return }
        isClosed = true
        shutdown(fd, SHUT_RDWR)
        Darwin.close(fd)
    }

    /// 切れても落ちない（SIGPIPE を出さない）、小さなパケットをすぐ送る、相手が消えたら気づく（10 秒無通信→2 秒おき 3 回）。
    private static func configure(_ fd: Int32) {
        var one: Int32 = 1
        let size = socklen_t(MemoryLayout<Int32>.size)
        setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, size)
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, size)
        setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, size)
        var idle: Int32 = 10
        var interval: Int32 = 2
        var count: Int32 = 3
        setsockopt(fd, IPPROTO_TCP, TCP_KEEPALIVE, &idle, size)
        setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &interval, size)
        setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &count, size)
    }
}

/// TCP の待ち受け（にせの機体と試験で使う）。
public final class TCPListener: @unchecked Sendable {
    private let fd: Int32
    /// 実際に待ち受けているポート（0 を渡したときは OS が選んだ番号）
    public let port: UInt16

    /// `loopbackOnly` が true なら 127.0.0.1 だけで待つ。
    public init(port: UInt16, loopbackOnly: Bool = true) throws {
        // init の途中では self を使えない（クロージャに捕まえられない）ので、ローカルの sock で準備してから入れる
        let sock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP)
        guard sock >= 0 else { throw UDPSocket.SocketError.create(errno) }
        var one: Int32 = 1
        setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &one, socklen_t(MemoryLayout<Int32>.size))

        var addr = sockaddr_in()
        addr.sin_len = UInt8(MemoryLayout<sockaddr_in>.size)
        addr.sin_family = sa_family_t(AF_INET)
        addr.sin_port = port.bigEndian
        addr.sin_addr = in_addr(s_addr: loopbackOnly ? inet_addr("127.0.0.1") : INADDR_ANY)
        let bound = withUnsafePointer(to: &addr) {
            $0.withMemoryRebound(to: sockaddr.self, capacity: 1) {
                bind(sock, $0, socklen_t(MemoryLayout<sockaddr_in>.size))
            }
        }
        guard bound == 0, listen(sock, 4) == 0 else {
            let e = errno
            Darwin.close(sock)
            throw UDPSocket.SocketError.bind(port: port, errno: e)
        }

        var actual = sockaddr_in()
        var len = socklen_t(MemoryLayout<sockaddr_in>.size)
        _ = withUnsafeMutablePointer(to: &actual) {
            $0.withMemoryRebound(to: sockaddr.self, capacity: 1) { getsockname(sock, $0, &len) }
        }
        fd = sock
        self.port = UInt16(bigEndian: actual.sin_port)
    }

    deinit {
        Darwin.close(fd)
    }

    /// 次の接続が来るまで待つ。
    public func accept() -> TCPConnection? {
        let c = Darwin.accept(fd, nil, nil)
        return c >= 0 ? TCPConnection(fd: c) : nil
    }
}
