// swift-tools-version:5.10
// 操縦アプリ（地上局）。画面(GroundStation)と通信係(GSLink)の2つの実行ファイルからなる。
// 設計の決定事項は Claude Doc「操縦アプリ 設計メモ」を参照。
import PackageDescription

let package = Package(
    name: "GroundStation",
    platforms: [.macOS(.v14)],
    products: [
        .executable(name: "GroundStation", targets: ["GroundStation"]),
        .executable(name: "GSLink", targets: ["GSLink"]),
        .executable(name: "FakeDrone", targets: ["FakeDrone"]),
    ],
    targets: [
        // 画面と通信係の両方が使う部品（ゲームパッドの値→操縦の指令、メッセージの形式、UDP）
        .target(name: "GSShared"),
        // 通信係：コントローラーを読み、50Hzで指令を作る。画面とは別プロセス
        .executableTarget(name: "GSLink", dependencies: ["GSShared"]),
        // 画面
        .executableTarget(name: "GroundStation", dependencies: ["GSShared"]),
        // にせの機体：機体の代わりに操縦を受け、ログを返す（表示と送受信の確認用）
        .executableTarget(name: "FakeDrone", dependencies: ["GSShared"]),
        .testTarget(name: "GSSharedTests", dependencies: ["GSShared"]),
    ]
)
