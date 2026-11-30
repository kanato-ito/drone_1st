import Foundation
#if canImport(Darwin)
import Darwin
#endif

/// 最小限の UDP ソケット（IPv4）。画面と通信係の間は 127.0.0.1、機体とは Wi-Fi で使う。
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

    /// `bindPort` を渡すとそのポートで受ける。`anyAddress` が false なら 127.0.0.1 だけ、
    /// true ならすべてのネットワーク（機体からのログを受ける用）。nil なら送るだけ。
    public init(bindPort: UInt16?, anyAddress: Bool = false) throws {
        fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP)
        guard fd >= 0 else { throw SocketError.create(errno) }

        if let port = bindPort {
            var addr = UDPSocket.loopback(port: port)
            if anyAddress { addr.sin_addr = in_addr(s_addr: INADDR_ANY) }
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
        send(data, to: UDPSocket.loopback(port: port))
    }

    /// host（"192.168.1.50" のような IPv4 の数字表記）:port へ送る。表記が不正なら false。
    @discardableResult
    public func send(_ data: Data, toHost host: String, port: UInt16) -> Bool {
        var addr = UDPSocket.loopback(port: port)
        guard inet_pton(AF_INET, host, &addr.sin_addr) == 1 else { return false }
        return send(data, to: addr)
    }

    private func send(_ data: Data, to address: sockaddr_in) -> Bool {
        var addr = address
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

    /// 1つ届くまで待ち、中身と送り主（IPv4 の数字表記とポート）を返す。
    public func receiveFrom(maxSize: Int = 65_507) -> (data: Data, host: String, port: UInt16)? {
        var buffer = [UInt8](repeating: 0, count: maxSize)
        var from = sockaddr_in()
        var len = socklen_t(MemoryLayout<sockaddr_in>.size)
        let n = buffer.withUnsafeMutableBytes { buf in
            withUnsafeMutablePointer(to: &from) {
                $0.withMemoryRebound(to: sockaddr.self, capacity: 1) {
                    recvfrom(fd, buf.baseAddress, maxSize, 0, $0, &len)
                }
            }
        }
        guard n >= 0 else { return nil }
        var text = [CChar](repeating: 0, count: Int(INET_ADDRSTRLEN))
        inet_ntop(AF_INET, &from.sin_addr, &text, socklen_t(INET_ADDRSTRLEN))
        return (Data(buffer[0..<n]), String(cString: text), UInt16(bigEndian: from.sin_port))
    }

    /// IPv4 の数字表記として正しいか。
    public static func isValidIPv4(_ host: String) -> Bool {
        var a = in_addr()
        return inet_pton(AF_INET, host, &a) == 1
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
