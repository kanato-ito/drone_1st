// swift-tools-version:5.10
// 操縦アプリ（地上局）の通信係(GSLink)と、にせの機体(FakeDrone)。画面(drone_console)は C++ で、console/ にある。
// 設計の決定事項は Claude Doc「操縦アプリ 設計メモ」を参照。
import PackageDescription

let package = Package(
    name: "GroundStation",
    platforms: [.macOS(.v14)],
    products: [
        .executable(name: "GSLink", targets: ["GSLink"]),
        .executable(name: "FakeDrone", targets: ["FakeDrone"]),
    ],
    targets: [
        // 通信係とにせの機体が使う部品（ゲームパッドの値→操縦の指令、メッセージの形式、UDP・TCP）
        .target(name: "GSShared"),
        // 通信係：コントローラーを読み、50Hzで指令を作る。画面とは別プロセス
        .executableTarget(name: "GSLink", dependencies: ["GSShared"]),
        // にせの機体：機体の代わりに操縦を受け、ログを返す（表示と送受信の確認用）
        .executableTarget(name: "FakeDrone", dependencies: ["GSShared"]),
        .testTarget(name: "GSSharedTests", dependencies: ["GSShared"]),
    ]
)
