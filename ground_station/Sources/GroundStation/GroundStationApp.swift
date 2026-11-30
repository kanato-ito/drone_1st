import AppKit
import SwiftUI

@main
struct GroundStationApp: App {
    @NSApplicationDelegateAdaptor(AppDelegate.self) private var appDelegate

    var body: some Scene {
        Window("操縦", id: "control") {
            ControlView()
                .environmentObject(appDelegate.model)
                .frame(minWidth: 520, minHeight: 460)
        }
    }
}

@MainActor
final class AppDelegate: NSObject, NSApplicationDelegate {
    let model = LinkModel()

    func applicationDidFinishLaunching(_ notification: Notification) {
        // swift run で起動しても、普通のアプリとして前に出るようにする
        NSApp.setActivationPolicy(.regular)
        NSApp.activate(ignoringOtherApps: true)
        model.start()
    }

    func applicationShouldTerminateAfterLastWindowClosed(_ sender: NSApplication) -> Bool {
        true
    }

    func applicationWillTerminate(_ notification: Notification) {
        model.stop()
    }
}
