import Foundation
#if canImport(Darwin)
import Darwin
#endif

/// 127.0.0.1 だけで使う、最小限の UDP ソケット。
/// 状態を持たない sendto/recvfrom にしているのは、相手がいない間も送る側が詰まったり
/// エラー状態に入ったりしないようにするため（画面が落ちても通信係は送り続ける）。
public final class UDPSocket: @unchecked Sendable {
    public enum SocketError: Error, CustomStringConvertible {
        case create(Int32)
        case bind(port: UInt16, errno: Int32)

        public var description: String {
            switch self {
            case .create(let e): return "socket() に失敗: \(String(cString: strerror(e)))"
            case .bind(let port, let e): return "ポート \(port) を取れない: \(String(cString: strerror(e)))"
            }
        }
    }

    private let fd: Int32

    /// `bindPort` を渡すと 127.0.0.1 のそのポートで受ける。nil なら送るだけ。
    public init(bindPort: UInt16?) throws {
        fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP)
        guard fd >= 0 else { throw SocketError.create(errno) }

        if let port = bindPort {
            var addr = UDPSocket.loopback(port: port)
            let result = withUnsafePointer(to: &addr) {
                $0.withMemoryRebound(to: sockaddr.self, capacity: 1) {
                    bind(fd, $0, socklen_t(MemoryLayout<sockaddr_in>.size))
                }
            }
            if result != 0 {
                let e = errno
                close(fd)
                throw SocketError.bind(port: port, errno: e)
            }
        }
    }

    deinit {
        close(fd)
    }

    /// 127.0.0.1:port へ送る。相手がいなくても失敗を気にしない。
    @discardableResult
    public func send(_ data: Data, toPort port: UInt16) -> Bool {
        var addr = UDPSocket.loopback(port: port)
        let sent = data.withUnsafeBytes { buf -> Int in
            withUnsafePointer(to: &addr) {
                $0.withMemoryRebound(to: sockaddr.self, capacity: 1) {
                    sendto(fd, buf.baseAddress, buf.count, 0, $0, socklen_t(MemoryLayout<sockaddr_in>.size))
                }
            }
        }
        return sent == data.count
    }

    /// 1つ届くまで待って返す（呼んだスレッドが止まる）。失敗したら nil。
    public func receive(maxSize: Int = 65_507) -> Data? {
        var buffer = [UInt8](repeating: 0, count: maxSize)
        let n = buffer.withUnsafeMutableBytes { recv(fd, $0.baseAddress, maxSize, 0) }
        guard n >= 0 else { return nil }
        return Data(buffer[0..<n])
    }

    private static func loopback(port: UInt16) -> sockaddr_in {
        var addr = sockaddr_in()
        addr.sin_len = UInt8(MemoryLayout<sockaddr_in>.size)
        addr.sin_family = sa_family_t(AF_INET)
        addr.sin_port = port.bigEndian
        addr.sin_addr = in_addr(s_addr: inet_addr("127.0.0.1"))
        return addr
    }
}
