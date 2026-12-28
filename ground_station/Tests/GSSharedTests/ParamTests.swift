import XCTest
@testable import GSShared

/// 設定 TCP の形式は、ファームの試験（firmware/test/test_comm_wire.c）と同じバイト列で確かめる。
final class ParamWireTests: XCTestCase {
    private func hex(_ s: String) -> [UInt8] {
        var out: [UInt8] = []
        var i = s.startIndex
        while i < s.endIndex {
            let j = s.index(i, offsetBy: 2)
            out.append(UInt8(s[i..<j], radix: 16)!)
            i = j
        }
        return out
    }

    func testSetAndGetMatchFirmware() {
        // SET_PARAM: type=1, 予備, param_id=20, request_id=0x01020304, value=1.5（長さ 12 のフレーム）
        XCTAssertEqual([UInt8](ParamWire.encodeSet(requestID: 0x0102_0304, paramID: 20, value: 1.5)),
                       hex("0c00" + "0100" + "1400" + "04030201" + "0000c03f"))
        // GET_PARAM: param_id=102, request_id=7（長さ 8）
        XCTAssertEqual([UInt8](ParamWire.encodeGet(requestID: 7, paramID: 102)),
                       hex("0800" + "0500" + "6600" + "07000000"))
    }

    func testReplyMatchesFirmware() {
        let b = hex("0c00" + "80" + "00" + "1400" + "05000000" + "00002040")
        XCTAssertEqual(ParamWire.parseReply(b),
                       .frame(.init(result: 0, paramID: 20, requestID: 5, value: 2.5), consumed: 14))
        XCTAssertEqual([UInt8](ParamWire.encodeReply(.init(result: 0, paramID: 20, requestID: 5, value: 2.5))), b)
    }

    func testReplyFraming() {
        let one = [UInt8](ParamWire.encodeReply(.init(result: 2, paramID: 102, requestID: 9, value: 500)))
        // 途中までは「まだ」
        for k in 0..<one.count {
            XCTAssertEqual(ParamWire.parseReply(Array(one[0..<k])), .needMore, "k=\(k)")
        }
        // 2 つ続けて
        let two = one + one
        guard case .frame(let r, let used) = ParamWire.parseReply(two) else { return XCTFail() }
        XCTAssertEqual(r.paramID, 102)
        XCTAssertEqual(used, 14)
        XCTAssertEqual(ParamWire.parseReply(Array(two[used...])), .frame(r, consumed: 14))
        // 長さが 12 でない・種類が 0x80 でない は不正
        XCTAssertEqual(ParamWire.parseReply(hex("0800")), .bad)
        XCTAssertEqual(ParamWire.parseReply(hex("0c0001")), .bad)
    }

    func testCommandParsingLikeFirmware() {
        XCTAssertEqual(ParamWire.parseCommand(hex("0c00" + "0100" + "1400" + "04030201" + "0000c03f" + "0800" + "05")),
                       .frame(.set(paramID: 20, requestID: 0x0102_0304, value: 1.5), consumed: 14))
        XCTAssertEqual(ParamWire.parseCommand(hex("0800" + "0500" + "6600" + "07000000")),
                       .frame(.get(paramID: 102, requestID: 7), consumed: 10))
        XCTAssertEqual(ParamWire.parseCommand(hex("0c00" + "02000000" + "05000000" + "01000000")),
                       .frame(.other(type: 2, requestID: 5), consumed: 14))
        // 不正：長さ 0、512 超（そろう前でも）、種類と長さが合わない、未知の種類（そろう前でも）
        XCTAssertEqual(ParamWire.parseCommand(hex("0000")), .bad)
        XCTAssertEqual(ParamWire.parseCommand(hex("0102")), .bad)
        XCTAssertEqual(ParamWire.parseCommand(hex("0002")), .needMore)
        XCTAssertEqual(ParamWire.parseCommand(hex("0800" + "0100" + "1400" + "04030201")), .bad)
        XCTAssertEqual(ParamWire.parseCommand(hex("0c0009")), .bad)
        XCTAssertEqual(ParamWire.parseCommand(hex("0c0000")), .bad)
        // 方策の断片：count=2 で 20B
        XCTAssertEqual(ParamWire.parseCommand(hex("1400" + "0300" + "0200" + "0a000000" + "10000000" + "0000803f" + "000000c0")),
                       .frame(.other(type: 3, requestID: 10), consumed: 22))
    }

    func testResultTexts() {
        XCTAssertEqual(ParamWire.resultText(1), "拒否：飛行指示待機ではありません")
        XCTAssertEqual(ParamWire.resultText(9), "不明な返事（9）")
    }
}

/// パラメータの表は docs/step4_comm.md 4章と同じか。
final class ParamTableTests: XCTestCase {
    func testTableShape() {
        XCTAssertEqual(ParamTable.all.count, 75)
        XCTAssertEqual(Set(ParamTable.all.map(\.id)).count, 75, "ID の重なり")
        XCTAssertEqual(Set(ParamTable.all.map(\.key)).count, 75, "名前の重なり")
        // PID の番号：外側 1 + 軸×6 + 項目、内側 20 + 軸×6 + 項目
        XCTAssertEqual(ParamTable.pidID(rate: false, axis: 0, term: 0), 1)
        XCTAssertEqual(ParamTable.pidID(rate: false, axis: 2, term: 5), 18)
        XCTAssertEqual(ParamTable.pidID(rate: true, axis: 0, term: 0), 20)
        XCTAssertEqual(ParamTable.pidID(rate: true, axis: 2, term: 5), 37)
        XCTAssertEqual(ParamTable.byID[22]?.key, "pid.rate[roll].kd")
        XCTAssertEqual(ParamTable.byID[16]?.key, "pid.angle[yaw].i_limit")
    }

    func testDefaults() {
        let d = ParamTable.defaults
        XCTAssertEqual(d[1], 4)      // 外側 roll kp
        XCTAssertEqual(d[17], 1.5)   // 外側 yaw out_limit
        XCTAssertEqual(d[20], 0.8)   // 内側 roll kp
        XCTAssertEqual(d[37], 50)    // 内側 yaw d_lpf_hz
        XCTAssertEqual(d[53], 0.6)
        XCTAssertEqual(d[102], 500)
        XCTAssertEqual(d[150], 1)
        XCTAssertTrue(ParamTable.isValid(d), "既定値は条件を満たす")
    }

    func testValidationLikeFirmware() {
        var v = ParamTable.defaults
        v[23] = 7 // 内側 roll i_limit > out_limit(6)
        XCTAssertFalse(ParamTable.isValid(v))

        v = ParamTable.defaults
        v[100] = 1.1 // 取り上げる傾き ≥ 非常停止する傾き
        XCTAssertFalse(ParamTable.isValid(v))

        v = ParamTable.defaults
        v[120] = 3.4 // 警告 < 下限
        XCTAssertFalse(ParamTable.isValid(v))

        v = ParamTable.defaults
        v[102] = 250.5 // 整数の項目に小数
        XCTAssertFalse(ParamTable.isValid(v))

        v = ParamTable.defaults
        v[150] = 101
        XCTAssertFalse(ParamTable.isValid(v))

        v = ParamTable.defaults
        v[2] = 0.5 // 外側 roll ki
        XCTAssertTrue(ParamTable.isValid(v))
    }
}

/// TCP の送り受けを、Mac の中（127.0.0.1）でやってみる。
final class TCPLoopbackTests: XCTestCase {
    func testRequestAndReply() throws {
        let listener = try TCPListener(port: 0)
        let server = Thread {
            guard let c = listener.accept() else { return }
            var rx: [UInt8] = []
            while true {
                guard case .data(let d) = c.receive(timeout: 2) else { return }
                rx += d
                if case .frame(.get(let id, let rid), let used) = ParamWire.parseCommand(rx) {
                    rx.removeFirst(used)
                    c.sendAll(ParamWire.encodeReply(.init(result: 0, paramID: id, requestID: rid, value: 42)))
                }
            }
        }
        server.start()

        let c = try TCPConnection.connect(host: "127.0.0.1", port: listener.port, timeout: 1)
        XCTAssertTrue(c.sendAll(ParamWire.encodeGet(requestID: 3, paramID: 102)))
        var rx: [UInt8] = []
        let deadline = Date().addingTimeInterval(2)
        while Date() < deadline {
            if case .data(let d) = c.receive(timeout: 0.1) { rx += d }
            if case .frame = ParamWire.parseReply(rx) { break }
        }
        XCTAssertEqual(ParamWire.parseReply(rx), .frame(.init(result: 0, paramID: 102, requestID: 3, value: 42), consumed: 14))
        c.close()
    }

    func testConnectRefused() {
        // 誰も待っていないポート（使ってすぐ閉じた番号）
        let port: UInt16
        do {
            let l = try TCPListener(port: 0)
            port = l.port
        } catch {
            return XCTFail("\(error)")
        }
        XCTAssertThrowsError(try TCPConnection.connect(host: "127.0.0.1", port: port, timeout: 1))
        XCTAssertThrowsError(try TCPConnection.connect(host: "abc", port: port, timeout: 1)) {
            XCTAssertEqual($0 as? TCPConnection.TCPError, .badAddress("abc"))
        }
    }
}
