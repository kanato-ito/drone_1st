import XCTest
@testable import GSShared

final class AButtonRouterTests: XCTestCase {
    /// GSLink と同じつなぎ方：A だけを振り分けて、Pilot に渡す。
    private struct Rig {
        var router = AButtonRouter()
        var pilot = Pilot()
        var now = 100.0

        /// 20ms 進める。戻り値は、機体へ送る旗と、画面に渡した A
        mutating func tick(use: Bool? = nil, _ press: (inout GamepadSnapshot) -> Void = { _ in }) -> (flags: ControlFlags, screenA: Bool) {
            now += 0.02
            if let use { router.request(use, now: now) }
            var pad = GamepadSnapshot()
            press(&pad)
            let a = router.route(pressed: pad.buttonA, now: now)
            XCTAssertFalse(a.pilot && a.screen, "両方には渡らない")
            pad.buttonA = a.pilot
            return (pilot.step(pad, dt: 0.02).flags, a.screen)
        }
    }

    private let pressA: (inout GamepadSnapshot) -> Void = { $0.buttonA = true }

    func testWithoutRequestAIsArm() {
        var rig = Rig()
        for _ in 0..<50 {
            let r = rig.tick(pressA)
            XCTAssertTrue(r.flags.contains(.armRequest))
            XCTAssertFalse(r.screenA)
        }
    }

    func testAGoesOnlyToScreenWhileRequested() {
        var rig = Rig()
        _ = rig.tick(use: true)
        for _ in 0..<50 {
            let r = rig.tick(use: true, pressA)
            XCTAssertFalse(r.flags.contains(.armRequest))
            XCTAssertTrue(r.screenA)
        }
    }

    /// Params で押したまま Flight に戻っても、アームにならない。離して押し直せばアーム。
    func testHeldAcrossSwitchToPilot() {
        var rig = Rig()
        _ = rig.tick(use: true, pressA)
        for _ in 0..<50 {
            let r = rig.tick(use: false, pressA)
            XCTAssertFalse(r.flags.contains(.armRequest))
            XCTAssertFalse(r.screenA)
        }
        _ = rig.tick(use: false)
        XCTAssertTrue(rig.tick(use: false, pressA).flags.contains(.armRequest))
    }

    /// アームのつもりで押したまま Params を開いても、決定にならない。
    func testHeldAcrossSwitchToScreen() {
        var rig = Rig()
        XCTAssertTrue(rig.tick(use: false, pressA).flags.contains(.armRequest))
        for _ in 0..<50 {
            let r = rig.tick(use: true, pressA)
            XCTAssertTrue(r.flags.isDisjoint(with: .armRequest) && !r.screenA)
        }
        _ = rig.tick(use: true)
        XCTAssertTrue(rig.tick(use: true, pressA).screenA)
    }

    /// 押したまま行って戻っても、離すまで効かない。
    func testHeldThereAndBack() {
        var rig = Rig()
        _ = rig.tick(use: true, pressA)
        _ = rig.tick(use: false, pressA)
        for _ in 0..<10 { XCTAssertFalse(rig.tick(use: true, pressA).screenA) }
    }

    /// 画面の指示が 0.3 秒途切れたら操縦に戻る。途切れたときに押していた A は、アームにならない。
    func testRequestTimesOut() {
        var router = AButtonRouter()
        router.request(true, now: 10)
        XCTAssertTrue(router.route(pressed: true, now: 10.29).screen)
        let held = router.route(pressed: true, now: 10.31)
        XCTAssertFalse(held.pilot || held.screen)
        _ = router.route(pressed: false, now: 10.33)
        XCTAssertTrue(router.route(pressed: true, now: 10.35).pilot)
    }

    /// 画面が A をどう使っていても、A が押されていてもいなくても、B は必ず非常停止、X は必ずディスアーム。
    /// 振り分けは機体の状態を見ない（引数に無い）ので、どの状態でも同じ。
    func testEstopAndDisarmAlwaysReachDrone() {
        for before in [nil, false, true] as [Bool?] {
            for after in [nil, false, true] as [Bool?] {
                for heldA in [false, true] {
                    var rig = Rig()
                    for _ in 0..<5 { _ = rig.tick(use: before) { $0.buttonA = heldA } }
                    let x = rig.tick(use: after) { $0.buttonA = heldA; $0.buttonX = true }
                    XCTAssertTrue(x.flags.contains(.disarm) && !x.flags.contains(.armRequest))
                    XCTAssertFalse(rig.pilot.estopLatched)
                    XCTAssertTrue(rig.tick(use: after) { $0.buttonA = heldA; $0.buttonB = true }.flags.contains(.estop))
                    XCTAssertTrue(rig.tick(use: after).flags.contains(.estop), "離しても立て続ける")
                }
            }
        }
    }
}
