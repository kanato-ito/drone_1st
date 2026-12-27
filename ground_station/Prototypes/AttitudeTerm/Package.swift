// swift-tools-version:5.10
// 試作：姿勢計の画像を、ターミナルの中（kitty の画像表示の方式）で動かし続けられるかを測る。
// 本番のアプリからは使わない。結論が出たら消してよい。
import PackageDescription

let package = Package(
    name: "AttitudeTerm",
    platforms: [.macOS(.v14)],
    targets: [
        // shm_open は引数の数が決まっていない C の関数で、Swift から直接呼べないので包む
        .target(name: "CShm"),
        .executableTarget(name: "AttitudeTerm", dependencies: ["CShm"]),
    ]
)
