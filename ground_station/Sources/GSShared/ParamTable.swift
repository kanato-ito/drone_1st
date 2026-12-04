import Foundation

/// 機体のパラメータの表（設定 TCP の param_id）。正本はリポジトリの docs/step4_comm.md 4章と firmware/src/params.c。
/// 番号・既定値・条件は機体と同じにする（ファームの表が変わったらここも直す）。
public enum ParamKind: String, Codable, Sendable {
    case float
    /// 整数（u32）。線の上では float で受け渡す
    case u32
    /// 整数（u16）
    case u16

    public var isInteger: Bool { self != .float }
}

public enum ParamGroup: String, CaseIterable, Sendable {
    case pid
    case attitude
    case airframe
    case safety
    case takeover
    case battery
    case descent
    case filter
    case comm

    public var title: String {
        switch self {
        case .pid: return "PID"
        case .attitude: return "姿勢推定"
        case .airframe: return "機体（推力の換算）"
        case .safety: return "安全"
        case .takeover: return "取り上げ（方策の見張り）"
        case .battery: return "電池"
        case .descent: return "非常時降下"
        case .filter: return "フィルタ"
        case .comm: return "通信"
        }
    }
}

public struct ParamDef: Identifiable, Sendable {
    public let id: UInt16
    /// ファームの項目名（params.h の名前）
    public let key: String
    /// 画面に出す名前
    public let label: String
    public let group: ParamGroup
    public let kind: ParamKind
    public let defaultValue: Float
    /// 単位（rad・rad/s・g・g（重力）・ms など。無ければ空）
    public let unit: String
    /// 条件（表示用。機体の params_validate と同じ内容）
    public let rule: String
    /// この値だけで判断できる条件（ほかの項目との関係は `ParamTable.isValid` で見る）
    let check: @Sendable (Float) -> Bool

    /// 値をこの項目の書き方で文字にする（整数は小数点なし、小数は短く）。
    public func format(_ value: Float) -> String {
        if kind.isInteger, value.isFinite, value == value.rounded(), abs(value) < 1e9 {
            return String(Int64(value))
        }
        return "\(value)"
    }

    /// 入力された文字を値にする。数として読めない・整数の項目に小数、などは nil。
    public func parse(_ text: String) -> Float? {
        let t = text.trimmingCharacters(in: .whitespaces)
        guard let v = Float(t), v.isFinite else { return nil }
        if kind.isInteger, v != v.rounded() { return nil }
        return v
    }

    /// 単独の条件と、整数の項目なら「負でない整数で型に入る」ことを満たすか。
    public func accepts(_ value: Float) -> Bool {
        guard value.isFinite else { return false }
        switch kind {
        case .float: break
        case .u32: guard value >= 0, value == value.rounded(), value <= 4_294_967_295 else { return false }
        case .u16: guard value >= 0, value == value.rounded(), value <= 65_535 else { return false }
        }
        return check(value)
    }
}

public enum ParamTable {
    public static let axes = ["roll", "pitch", "yaw"]
    public static let axisLabels = ["ロール", "ピッチ", "ヨー"]
    public static let pidTerms = ["kp", "ki", "kd", "i_limit", "out_limit", "d_lpf_hz"]
    public static let pidTermLabels = ["P", "I", "D", "I の上限", "出力の上限", "D のフィルタ"]
    /// 外側（角度）ループの最初の ID。ID = 1 + 軸×6 + 項目
    public static let pidAngleBase: UInt16 = 1
    /// 内側（角速度）ループの最初の ID。ID = 20 + 軸×6 + 項目
    public static let pidRateBase: UInt16 = 20

    public static func pidID(rate: Bool, axis: Int, term: Int) -> UInt16 {
        (rate ? pidRateBase : pidAngleBase) + UInt16(axis * 6 + term)
    }

    private static let nonNegative: @Sendable (Float) -> Bool = { $0 >= 0 }
    private static let positive: @Sendable (Float) -> Bool = { $0 > 0 }
    private static let noCheck: @Sendable (Float) -> Bool = { _ in true }

    private static func pidDefs() -> [ParamDef] {
        // 既定値（軸ごと、項目の順）：外側 roll/pitch = 4, 0, 0, 0, 3, 0、yaw = 2, 0, 0, 0, 1.5, 0
        //                         内側 roll/pitch = 0.8, 1, 0, 1, 6, 50、yaw = 0.5, 0.5, 0, 0.5, 3, 50
        let angleDefaults: [[Float]] = [[4, 0, 0, 0, 3, 0], [4, 0, 0, 0, 3, 0], [2, 0, 0, 0, 1.5, 0]]
        let rateDefaults: [[Float]] = [[0.8, 1, 0, 1, 6, 50], [0.8, 1, 0, 1, 6, 50], [0.5, 0.5, 0, 0.5, 3, 50]]
        // 外側は「角度の誤差 [rad] → 角速度の目標 [rad/s]」、内側は「角速度の誤差 [rad/s] → 1モーターあたりの推力 [g]」
        let angleUnits = ["", "", "", "rad/s", "rad/s", "Hz"]
        let rateUnits = ["", "", "", "g", "g", "Hz"]
        var defs: [ParamDef] = []
        for rate in [false, true] {
            for axis in 0..<3 {
                for term in 0..<6 {
                    let loop = rate ? "rate" : "angle"
                    defs.append(ParamDef(
                        id: pidID(rate: rate, axis: axis, term: term),
                        key: "pid.\(loop)[\(axes[axis])].\(pidTerms[term])",
                        label: "\(rate ? "内側" : "外側") \(axisLabels[axis]) \(pidTermLabels[term])",
                        group: .pid,
                        kind: .float,
                        defaultValue: (rate ? rateDefaults : angleDefaults)[axis][term],
                        unit: (rate ? rateUnits : angleUnits)[term],
                        rule: term == 3 ? "0 以上、出力の上限以下" : "0 以上",
                        check: nonNegative
                    ))
                }
            }
        }
        return defs
    }

    private static func def(
        _ id: UInt16, _ key: String, _ label: String, _ group: ParamGroup, _ kind: ParamKind,
        _ defaultValue: Float, _ unit: String, _ rule: String, _ check: @escaping @Sendable (Float) -> Bool
    ) -> ParamDef {
        ParamDef(id: id, key: key, label: label, group: group, kind: kind, defaultValue: defaultValue,
                 unit: unit, rule: rule, check: check)
    }

    private static let otherDefs: [ParamDef] = [
        def(38, "pid.i_enable_thrust_g", "I を効かせ始める推力", .pid, .float, 9, "g", "0 以上", nonNegative),

        def(40, "attitude.tau_s", "相補フィルタの時定数", .attitude, .float, 2, "s", "> 0", positive),
        def(41, "attitude.still_gyro_std_rps", "静止判定：ジャイロのばらつき", .attitude, .float, 0.02, "rad/s", "0 以上", nonNegative),
        def(42, "attitude.still_gyro_abs_max_rps", "静止判定：ジャイロの最大", .attitude, .float, 0.1, "rad/s", "0 以上", nonNegative),
        def(43, "attitude.still_accel_tol_g", "静止判定：加速度の許容", .attitude, .float, 0.05, "g（重力）", "0 以上", nonNegative),
        def(44, "attitude.still_hold_ms", "静止判定：続く時間", .attitude, .u32, 1000, "ms", "整数", noCheck),
        def(45, "attitude.still_window_s", "静止判定：窓の長さ", .attitude, .float, 0.25, "s", "> 0", positive),
        def(46, "attitude.bias_tau_s", "ジャイロのずれ推定の時定数", .attitude, .float, 1, "s", "> 0", positive),

        def(50, "airframe.thrust_k_g_per_vduty", "推力の係数", .airframe, .float, 9.4, "g/(V·duty)", "> 0", positive),
        def(51, "airframe.voltage_min_calc_v", "推力の計算に使う電圧の下限", .airframe, .float, 3, "V", "> 0", positive),
        def(52, "airframe.throttle_full_thrust_g", "スロットル 1 のときの推力", .airframe, .float, 28, "g", "0 以上", nonNegative),
        def(53, "airframe.duty_max", "デューティの上限", .airframe, .float, 0.6, "", "0 < x ≤ 1", { $0 > 0 && $0 <= 1 }),

        def(101, "safety.tilt_estop_rad", "非常停止する傾き", .safety, .float, 1.0472, "rad", "0 < x ≤ π", { $0 > 0 && $0 <= .pi }),
        def(102, "safety.comm_timeout_ms", "通信途絶とみなす時間", .safety, .u32, 500, "ms", "整数、> 0", positive),
        def(103, "safety.imu_timeout_us", "IMU が来ないとみなす時間", .safety, .u32, 5000, "µs", "整数、> 0", positive),
        def(104, "safety.wdt_timeout_ms", "ウォッチドッグの時間（次の起動から）", .safety, .u32, 100, "ms", "整数、20 以上", { $0 >= 20 }),
        def(105, "safety.arm_level_tol_rad", "アームできる傾きの許容", .safety, .float, 0.1745, "rad", "> 0", positive),
        def(106, "safety.arm_throttle_tol", "アームできるスロットルの上限", .safety, .float, 0.05, "", "0 以上", nonNegative),
        def(107, "safety.idle_throttle", "アイドルのスロットル", .safety, .float, 0.05, "", "0 ≤ x < 1", { $0 >= 0 && $0 < 1 }),

        def(100, "guard.tilt_takeover_rad", "PID が取り上げる傾き", .takeover, .float, 0.5236, "rad", "0 < x < 非常停止する傾き", positive),
        def(110, "guard.rate_takeover_rps", "PID が取り上げる角速度", .takeover, .float, 8, "rad/s", "> 0", positive),
        def(111, "guard.policy_sat_ratio", "方策の飽和とみなす割合", .takeover, .float, 0.95, "", "0 < x ≤ 1", { $0 > 0 && $0 <= 1 }),
        def(112, "guard.policy_sat_cycles", "方策の飽和が続く周期数", .takeover, .u16, 50, "周期", "整数、1〜65535", { $0 >= 1 }),
        def(113, "guard.policy_budget_us", "方策の計算時間の上限", .takeover, .u32, 600, "µs", "整数、> 0", positive),

        def(120, "battery.v_low", "電圧低下の警告", .battery, .float, 3.6, "V", "下限 ≤ x ≤ 上限", positive),
        def(121, "battery.adc_divider_ratio", "分圧比", .battery, .float, 2, "", "> 0", positive),
        def(122, "battery.lpf_tau_s", "電圧のフィルタの時定数", .battery, .float, 1, "s", "> 0", positive),
        def(123, "battery.adc_vref_v", "ADC の基準電圧", .battery, .float, 3.3, "V", "> 0", positive),
        def(124, "battery.v_max", "電圧の上限", .battery, .float, 4.35, "V", "下限 < x、警告 ≤ x", noCheck),
        def(125, "battery.v_min", "電圧の下限", .battery, .float, 3.5, "V", "x < 上限、x ≤ 警告", noCheck),
        def(126, "battery.low_hold_ms", "電圧低下が続く時間", .battery, .u32, 500, "ms", "整数", noCheck),

        def(130, "descent.thrust_ratio", "降下の推力の割合", .descent, .float, 0.9, "", "0 < x ≤ 1", { $0 > 0 && $0 <= 1 }),
        def(131, "descent.max_time_ms", "降下の最大時間", .descent, .u32, 3000, "ms", "整数、> 0", positive),
        def(132, "descent.shock_g", "着地とみなす衝撃", .descent, .float, 3, "g（重力）", "0 以上", nonNegative),
        def(133, "descent.quiet_rate_rps", "静かになったとみなす角速度", .descent, .float, 0.3, "rad/s", "0 以上", nonNegative),
        def(134, "descent.quiet_accel_tol_g", "静かになったとみなす加速度の許容", .descent, .float, 0.1, "g（重力）", "0 以上", nonNegative),
        def(135, "descent.quiet_hold_ms", "静かな状態が続く時間", .descent, .u32, 500, "ms", "整数", noCheck),

        def(140, "gyro_filter.cutoff_hz", "ジャイロのフィルタ（0 で無し）", .filter, .float, 80, "Hz", "0〜1000", { $0 >= 0 && $0 <= 1000 }),

        def(150, "comm.log_every_n", "ログの間引き（n 周期に 1 件）", .comm, .u32, 1, "", "整数、1〜100", { $0 >= 1 && $0 <= 100 }),
    ]

    /// すべての項目（PID、そのほかの順）
    public static let all: [ParamDef] = pidDefs() + otherDefs

    public static let byID: [UInt16: ParamDef] = Dictionary(uniqueKeysWithValues: all.map { ($0.id, $0) })

    public static var defaults: [UInt16: Float] {
        Dictionary(uniqueKeysWithValues: all.map { ($0.id, $0.defaultValue) })
    }

    public static func items(in group: ParamGroup) -> [ParamDef] {
        all.filter { $0.group == group }
    }

    /// 値の組全体が機体の条件（params_validate）を満たすか。にせの機体が、受け付けるかどうかの判断に使う。
    public static func isValid(_ values: [UInt16: Float]) -> Bool {
        for d in all {
            guard let v = values[d.id], d.accepts(v) else { return false }
        }
        func v(_ id: UInt16) -> Float { values[id] ?? .nan }
        for rate in [false, true] {
            for axis in 0..<3 where !(v(pidID(rate: rate, axis: axis, term: 3)) <= v(pidID(rate: rate, axis: axis, term: 4))) {
                return false
            }
        }
        guard v(100) < v(101) else { return false }
        guard v(125) < v(124), v(125) <= v(120), v(120) <= v(124) else { return false }
        return true
    }
}
