import Foundation

/// 機体のログの通し番号を追いかけて、届かなかったレコード・重なって届いたパケット・機体の再起動を見分ける。
///
/// - 同じパケットが2回届くことがある（2026-12-05 実機で、約 8 秒ごとに 1 回、バイト単位で同じものが 0.1ms 後に届いた）。
///   すでに受けた番号までのパケットは「重なり」として捨て、再起動とはみなさない
/// - 番号が `rebootBackJump` より大きく戻ったときだけ、機体が再起動したとみなして数え直す
///   （起動から約 1 秒以内にもう一度再起動した場合は見分けられないが、Wi-Fi の接続だけで十数秒かかるので起きない）
/// - 間引き（log_every_n）があっても数え違えないよう、同じパケットの中の番号の差を刻みとして使う
public struct LogSeqTracker: Sendable {
    public enum Verdict: Equatable, Sendable {
        /// 新しいレコード。`missing` は前のパケットとの間で届かなかった数
        case fresh(missing: UInt64)
        /// すでに受けた番号だけのパケット（重なり・入れ違い）。捨てる
        case duplicate
        /// 番号が大きく戻った（機体が再起動した）。`from` は前の最後の番号
        case rebooted(from: UInt32)
    }

    /// これより大きく戻ったら再起動とみなす（約 1 秒ぶんのレコード）
    public static let rebootBackJump: UInt32 = 1000

    public private(set) var lastSeq: UInt32?
    public private(set) var stride: UInt32 = 1

    public init() {}

    /// 1 パケットぶんの通し番号（パケットの中の順）を渡す。
    public mutating func accept(_ seqs: [UInt32]) -> Verdict {
        guard let first = seqs.first, let lastInPacket = seqs.last else { return .duplicate }
        if seqs.count >= 2, seqs[1] > seqs[0] {
            stride = seqs[1] - seqs[0]
        }
        guard let last = lastSeq else {
            lastSeq = lastInPacket
            return .fresh(missing: 0)
        }
        if lastInPacket <= last {
            if last - lastInPacket > Self.rebootBackJump {
                lastSeq = lastInPacket
                return .rebooted(from: last)
            }
            return .duplicate
        }
        // 前の最後より後ろの部分だけ数える（入れ違いで一部重なっていても）
        var missing: UInt64 = 0
        if first > last {
            let steps = (first - last) / max(stride, 1)
            if steps > 1 { missing = UInt64(steps - 1) }
        }
        lastSeq = lastInPacket
        return .fresh(missing: missing)
    }
}
