import XCTest
@testable import GSShared

final class PilotTests: XCTestCase {
    private func pad(_ configure: (inout GamepadSnapshot) -> Void = { _ in }) -> GamepadSnapshot {
        var p = GamepadSnapshot()
        configure(&p)
        return p
    }

    func testStartsAtZeroThrottle() {
        var pilot = Pilot()
        let cmd = pilot.step(pad(), dt: 0.02)
        XCTAssertEqual(cmd.throttle, 0)
        XCTAssertEqual(cmd.flags, [])
    }

    func testThrottleIncreasesWhileHeldAndKeepsWhenReleased() {
        var pilot = Pilot() // 0.25/秒
        for _ in 0..<50 { _ = pilot.step(pad { $0.leftY = 1 }, dt: 0.02) } // 1秒
        XCTAssertEqual(pilot.throttle, 0.25, accuracy: 1e-4)
        for _ in 0..<50 { _ = pilot.step(pad(), dt: 0.02) } // 離す
        XCTAssertEqual(pilot.throttle, 0.25, accuracy: 1e-4)
    }

    func testThrottleIsClamped() {
        var pilot = Pilot()
        for _ in 0..<500 { _ = pilot.step(pad { $0.leftY = 1 }, dt: 0.02) }
        XCTAssertEqual(pilot.throttle, 1)
        for _ in 0..<500 { _ = pilot.step(pad { $0.leftY = -1 }, dt: 0.02) }
        XCTAssertEqual(pilot.throttle, 0)
    }

    func testDeadzoneIgnoresSmallStick() {
        var pilot = Pilot()
        for _ in 0..<100 { _ = pilot.step(pad { $0.leftY = 0.09; $0.rightX = -0.05 }, dt: 0.02) }
        XCTAssertEqual(pilot.throttle, 0)
        XCTAssertEqual(pilot.step(pad { $0.rightX = 0.05 }, dt: 0.02).roll, 0)
    }

    func testDeadzoneRescalesToFullRange() {
        var pilot = Pilot()
        let cmd = pilot.step(pad { $0.rightX = 1; $0.rightY = -1 }, dt: 0.02)
        XCTAssertEqual(cmd.roll, pilot.config.maxTiltRadians, accuracy: 1e-6)
        XCTAssertEqual(cmd.pitch, -pilot.config.maxTiltRadians, accuracy: 1e-6)
    }

    func testLeftShoulderZeroesThrottle() {
        var pilot = Pilot()
        for _ in 0..<100 { _ = pilot.step(pad { $0.leftY = 1 }, dt: 0.02) }
        XCTAssertGreaterThan(pilot.throttle, 0)
        // LB を押している間は、スティックを上げても 0 のまま
        let cmd = pilot.step(pad { $0.leftShoulder = true; $0.leftY = 1 }, dt: 0.02)
        XCTAssertEqual(cmd.throttle, 0)
    }

    func testEstopLatchesUntilCleared() {
        var pilot = Pilot()
        XCTAssertTrue(pilot.step(pad { $0.buttonB = true }, dt: 0.02).flags.contains(.estop))
        XCTAssertTrue(pilot.step(pad(), dt: 0.02).flags.contains(.estop), "離しても立て続ける")
        pilot.resetForDisconnect()
        XCTAssertTrue(pilot.step(pad(), dt: 0.02).flags.contains(.estop), "切断でも下ろさない")
        pilot.clearEstop()
        XCTAssertFalse(pilot.step(pad(), dt: 0.02).flags.contains(.estop))
    }

    func testArmRequestOnlyWhileHeld() {
        var pilot = Pilot()
        XCTAssertTrue(pilot.step(pad { $0.buttonA = true }, dt: 0.02).flags.contains(.armRequest))
        XCTAssertFalse(pilot.step(pad(), dt: 0.02).flags.contains(.armRequest))
    }

    func testDisarmAndEstopOverrideArm() {
        var pilot = Pilot()
        let both = pilot.step(pad { $0.buttonA = true; $0.buttonX = true }, dt: 0.02)
        XCTAssertEqual(both.flags, [.disarm])
        _ = pilot.step(pad { $0.buttonB = true }, dt: 0.02)
        let afterEstop = pilot.step(pad { $0.buttonA = true }, dt: 0.02)
        XCTAssertEqual(afterEstop.flags, [.estop])
    }

    func testFlagBitsMatchFirmware() {
        // firmware/include/control_packet.h の CTRL_FLAG_*
        XCTAssertEqual(ControlFlags.armRequest.rawValue, 1)
        XCTAssertEqual(ControlFlags.disarm.rawValue, 2)
        XCTAssertEqual(ControlFlags.estop.rawValue, 4)
        XCTAssertEqual(ControlFlags.takeoverPID.rawValue, 8)
    }

    func testDisconnectResetsThrottle() {
        var pilot = Pilot()
        for _ in 0..<100 { _ = pilot.step(pad { $0.leftY = 1 }, dt: 0.02) }
        pilot.resetForDisconnect()
        XCTAssertEqual(pilot.throttle, 0)
    }

    func testYawWrapsAround() {
        var pilot = Pilot() // 90°/秒
        for _ in 0..<150 { _ = pilot.step(pad { $0.leftX = -1 }, dt: 0.02) } // 左へ 3 秒 = +270°
        XCTAssertEqual(pilot.yaw, -.pi / 2, accuracy: 1e-3)
        XCTAssertLessThanOrEqual(abs(pilot.yaw), .pi)
    }

    func testLargeDtIsLimited() {
        var pilot = Pilot()
        _ = pilot.step(pad { $0.leftY = 1 }, dt: 5) // 止まっていた後でも 0.1 秒ぶんだけ
        XCTAssertEqual(pilot.throttle, 0.025, accuracy: 1e-5)
    }

    func testStatusRoundTrip() throws {
        var status = LinkStatus()
        status.seq = 42
        status.controllerConnected = true
        var cmd = ControlCommand()
        cmd.throttle = 0.5
        cmd.flags = [.armRequest, .takeoverPID]
        status.command = cmd
        let data = try XCTUnwrap(LinkCoding.encode(status))
        XCTAssertEqual(LinkCoding.decode(LinkStatus.self, from: data), status)
        let req = try XCTUnwrap(LinkCoding.encode(LinkRequest.clearEstop))
        XCTAssertEqual(LinkCoding.decode(LinkRequest.self, from: req), .clearEstop)
    }

    /// 画面の操作に使うボタンは、機体へ送る操縦に影響しない。
    func testScreenButtonsDoNotChangeCommand() {
        let screenButtons: [(inout GamepadSnapshot) -> Void] = [
            { $0.rightShoulder = true }, { $0.dpadUp = true }, { $0.dpadDown = true },
            { $0.dpadLeft = true }, { $0.dpadRight = true },
            { $0.leftTrigger = 1 }, { $0.rightTrigger = 1 },
        ]
        let flying: [(inout GamepadSnapshot) -> Void] = [
            { _ in }, { $0.leftY = 1; $0.rightX = 0.5 }, { $0.buttonA = true }, { $0.leftShoulder = true }, { $0.buttonB = true },
        ]
        for press in screenButtons + [{ p in screenButtons.forEach { $0(&p) } }] {
            var plain = Pilot(), pressed = Pilot()
            for fly in flying {
                let expected = plain.step(pad(fly), dt: 0.02)
                XCTAssertEqual(pressed.step(pad { fly(&$0); press(&$0) }, dt: 0.02), expected)
            }
            XCTAssertEqual(pressed.estopLatched, plain.estopLatched)
        }
    }
}
