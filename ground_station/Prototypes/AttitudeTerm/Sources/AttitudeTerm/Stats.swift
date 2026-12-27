import Darwin
import Foundation

func nowMs() -> Double {
    Double(DispatchTime.now().uptimeNanoseconds) / 1e6
}

/// 測った値の集まり [ms]
struct Samples {
    private(set) var values: [Double] = []

    mutating func add(_ v: Double) { values.append(v) }

    var mean: Double { values.isEmpty ? 0 : values.reduce(0, +) / Double(values.count) }
    var last: Double { values.last ?? 0 }

    func percentile(_ p: Double) -> Double {
        guard !values.isEmpty else { return 0 }
        let sorted = values.sorted()
        return sorted[min(sorted.count - 1, Int(Double(sorted.count) * p))]
    }

    var summary: String {
        String(format: "mean %6.2f  p95 %6.2f  max %6.2f ms", mean, percentile(0.95), values.max() ?? 0)
    }
}

struct Stats {
    /// SwiftUI で描いて画像にする時間
    var render = Samples()
    /// PNG か共有メモリにする時間
    var encode = Samples()
    /// 端末へ書き込む時間（端末が詰まっていると延びる）
    var write = Samples()
    /// 書き始めてから、端末が「画像を受け取った」と返すまで（画面に光るまでではない）
    var reply = Samples()
    /// 画像を出した間隔
    var interval = Samples()
    var frames = 0
    /// 前の画像の返事がまだで、1回休んだ数
    var skipped = 0
    var errors = 0
    var lastError = ""
    var bytes = 0

    /// このプロセスが使った CPU 時間 [秒]
    static var cpuSeconds: Double {
        var u = rusage()
        getrusage(RUSAGE_SELF, &u)
        func seconds(_ t: timeval) -> Double { Double(t.tv_sec) + Double(t.tv_usec) / 1e6 }
        return seconds(u.ru_utime) + seconds(u.ru_stime)
    }
}

/// にせの姿勢。ゆっくりした揺れに、速い小さな揺れを重ねる。
struct FakeAttitude {
    var roll: Float
    var pitch: Float
    var targetRoll: Float
    var targetPitch: Float
    var yaw: Float
    var targetYaw: Float

    init(at t: Double) {
        targetRoll = Float(0.35 * sin(t * 0.9))
        targetPitch = Float(0.20 * sin(t * 0.6))
        // ヨーは ±180° をまたぐように動かす
        targetYaw = Self.wrap(3.6 * sin(t * 0.3))
        yaw = Self.wrap(3.6 * sin(t * 0.3 - 0.1) + 0.02 * sin(t * 7))
        roll = Float(0.35 * sin(t * 0.9 - 0.25) + 0.02 * sin(t * 11))
        pitch = Float(0.20 * sin(t * 0.6 - 0.2) + 0.015 * sin(t * 9))
    }

    /// -π...π に直す
    private static func wrap(_ a: Double) -> Float { Float(atan2(sin(a), cos(a))) }
}
