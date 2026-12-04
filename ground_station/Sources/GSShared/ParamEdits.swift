import Foundation

/// Mac に保存する「値の組」。機体は起動のたびに既定値に戻るので、試験台で決めた値をここに残して送り直す。
/// JSON で保存する（人が読んでも分かるよう、番号と項目名の両方を書く）。
public struct ParamSet: Codable, Equatable, Sendable {
    public struct Item: Codable, Equatable, Sendable {
        public var id: UInt16
        public var key: String
        public var value: Float

        public init(id: UInt16, key: String, value: Float) {
            self.id = id
            self.key = key
            self.value = value
        }
    }

    public var format = "d1params"
    public var version = 1
    public var name: String
    public var savedAt: Date
    public var items: [Item]

    public init(name: String, savedAt: Date = Date(), items: [Item]) {
        self.name = name
        self.savedAt = savedAt
        self.items = items
    }

    public func encoded() throws -> Data {
        let e = JSONEncoder()
        e.outputFormatting = [.prettyPrinted, .sortedKeys]
        e.dateEncodingStrategy = .iso8601
        return try e.encode(self)
    }

    public static func decode(_ data: Data) throws -> ParamSet {
        let d = JSONDecoder()
        d.dateDecodingStrategy = .iso8601
        return try d.decode(ParamSet.self, from: data)
    }
}

/// 画面で書き換えた値（まだ機体に送っていないもの）。表示のための判断をここに集め、試験できるようにする。
public struct ParamEdits: Equatable, Sendable {
    /// ID → 入力欄の文字
    public private(set) var texts: [UInt16: String] = [:]
    /// 送った項目 → 送ったときに見えていた lastWrite の番号（返事が来たか見分ける）
    public private(set) var awaiting: [UInt16: UInt32] = [:]

    public init() {}

    /// 入力欄に出す文字：書き換えていればその文字、なければ機体の今の値（読めていなければ空）。
    public func text(for id: UInt16, current: Float?) -> String {
        if let t = texts[id] { return t }
        guard let def = ParamTable.byID[id], let current else { return "" }
        return def.format(current)
    }

    /// 入力欄が書き換えられた。機体の今の値と同じ文字に戻したら、書き換えは無かったことにする。
    public mutating func setText(_ text: String, for id: UInt16, current: Float?) {
        if let def = ParamTable.byID[id], let current, text == def.format(current) {
            texts[id] = nil
        } else {
            texts[id] = text
        }
    }

    /// 書き換えた値として読めるか（読めなければ nil）
    public func parsed(_ id: UInt16) -> Float? {
        guard let t = texts[id], let def = ParamTable.byID[id] else { return nil }
        return def.parse(t)
    }

    /// 機体の今の値と違う（送るべき）変更があるか。読めない文字も「変更あり」とする。
    public func isChanged(_ id: UInt16, current: Float?) -> Bool {
        guard texts[id] != nil else { return false }
        guard let v = parsed(id) else { return true }
        return v != current
    }

    /// 数として読めない・整数の項目に小数・単独の条件に合わない、のどれか。
    public func isInvalid(_ id: UInt16) -> Bool {
        guard texts[id] != nil else { return false }
        guard let v = parsed(id), let def = ParamTable.byID[id] else { return true }
        return !def.accepts(v)
    }

    public func changedIDs(_ entries: [UInt16: ParamEntry]) -> [UInt16] {
        ParamTable.all.map(\.id).filter { isChanged($0, current: entries[$0]?.value) }
    }

    public func invalidIDs() -> [UInt16] {
        ParamTable.all.map(\.id).filter { isInvalid($0) }
    }

    /// 送る変更（表の順）。読めない値は含めない。
    public func writes(_ entries: [UInt16: ParamEntry]) -> [ParamWrite] {
        changedIDs(entries).compactMap { id in parsed(id).map { ParamWrite(id: id, value: $0) } }
    }

    /// 送ったことを覚える。返事が来たら `reconcile` で片づける。
    public mutating func markSent(_ writes: [ParamWrite], entries: [UInt16: ParamEntry]) {
        for w in writes {
            awaiting[w.id] = entries[w.id]?.lastWrite?.serial ?? 0
        }
    }

    /// 送った変更の返事が来ていたら片づける：機体の値が入力と同じになっていれば書き換えを消す。
    /// 拒否されたものは、理由を見て直せるよう書き換えを残す。
    public mutating func reconcile(with status: ParamStatus) {
        for (id, sentSerial) in awaiting {
            guard let e = status.entries[id], let w = e.lastWrite, w.serial != sentSerial, !e.pending else { continue }
            awaiting[id] = nil
            if w.accepted, let v = parsed(id), e.value == v {
                texts[id] = nil
            }
        }
    }

    public mutating func discardAll() {
        texts.removeAll()
        awaiting.removeAll()
    }

    /// 保存した組を入力欄に入れる（送るのは人が確かめてから）。機体の今の値と同じ項目は入れない。
    /// 戻り値：入れた数と、表に無い・名前が合わない項目の名前。
    @discardableResult
    public mutating func load(_ set: ParamSet, entries: [UInt16: ParamEntry]) -> (changed: Int, skipped: [String]) {
        var changed = 0
        var skipped: [String] = []
        for item in set.items {
            guard let def = ParamTable.byID[item.id], def.key == item.key else {
                skipped.append("\(item.key)（\(item.id)）")
                continue
            }
            let current = entries[item.id]?.value
            if current == item.value {
                texts[item.id] = nil
            } else {
                texts[item.id] = def.format(item.value)
                changed += 1
            }
        }
        return (changed, skipped)
    }

    /// 保存する組：書き換えていればその値、なければ機体の今の値。どちらも無い項目は入れない。
    public func snapshot(name: String, entries: [UInt16: ParamEntry], at date: Date = Date()) -> (set: ParamSet, missing: Int) {
        var items: [ParamSet.Item] = []
        var missing = 0
        for def in ParamTable.all {
            let value = texts[def.id] != nil ? parsed(def.id) : entries[def.id]?.value
            if let value {
                items.append(ParamSet.Item(id: def.id, key: def.key, value: value))
            } else {
                missing += 1
            }
        }
        return (ParamSet(name: name, savedAt: date, items: items), missing)
    }
}
