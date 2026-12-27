import CShm
import Foundation
import ImageIO
import SwiftUI
import UniformTypeIdentifiers

/// 画像をターミナルへ渡す方法。
enum Medium: String, CaseIterable {
    /// PNG を文字列（base64）にして、端末の出力にそのまま流す。SSH 越しでも使える
    case png
    /// 生の画素を共有メモリに置き、名前だけを伝える。同じ Mac の中だけで使える
    case shm
}

enum FrameError: Error, CustomStringConvertible {
    case render, encode, sharedMemory(Int32)

    var description: String {
        switch self {
        case .render: return "計器の絵を描けない"
        case .encode: return "絵を画像に直せない"
        case .sharedMemory(let e): return "共有メモリを作れない（\(e)）"
        }
    }
}

/// 計器を SwiftUI で描いて画像にし、kitty の方式の命令にする。
@MainActor
enum FrameImage {
    static func render(_ attitude: FakeAttitude, pixels: Int) throws -> CGImage {
        let view = InstrumentPanel(attitude: attitude)
            .environment(\.colorScheme, .dark)
        let renderer = ImageRenderer(content: view)
        renderer.scale = CGFloat(pixels) / InstrumentPanel.size.width
        guard let image = renderer.cgImage else { throw FrameError.render }
        return image
    }

    static func command(_ image: CGImage, id: UInt32, columns: Int, rows: Int, medium: Medium) throws -> [UInt8] {
        // C=1：表示してもカーソルを動かさない。q を付けないので、処理が済むと返事が来る
        let common = "a=T,i=\(id),c=\(columns),r=\(rows),C=1"
        switch medium {
        case .png:
            let base64 = [UInt8](try pngData(image).base64EncodedData())
            return chunked(base64, header: "\(common),f=100")
        case .shm:
            let pixels = try rgba(image)
            let name = sharedMemoryName(id)
            let error = pixels.withUnsafeBytes { cshm_write(name, $0.baseAddress!, $0.count) }
            guard error == 0 else { throw FrameError.sharedMemory(error) }
            let payload = Data(name.utf8).base64EncodedString()
            let keys = "\(common),f=32,t=s,s=\(image.width),v=\(image.height),S=\(pixels.count)"
            return Array("\u{1b}_G\(keys);\(payload)\u{1b}\\".utf8)
        }
    }

    static func sharedMemoryName(_ id: UInt32) -> String {
        "/attterm-\(getpid())-\(id)"
    }

    /// 端末が読まずに残した共有メモリを消す（ふつうは端末が消す）。
    static func removeSharedMemory(_ id: UInt32) {
        cshm_unlink(sharedMemoryName(id))
    }

    /// 1回の命令に入れられるのは 4096 文字までなので、分けて送る。
    private static func chunked(_ payload: [UInt8], header: String) -> [UInt8] {
        var out: [UInt8] = []
        out.reserveCapacity(payload.count + payload.count / 200 + 200)
        var start = 0
        while start < payload.count {
            let end = min(start + 4096, payload.count)
            let more = end < payload.count ? 1 : 0
            out.append(contentsOf: Array((start == 0 ? "\u{1b}_G\(header),m=\(more);" : "\u{1b}_Gm=\(more);").utf8))
            out.append(contentsOf: payload[start..<end])
            out.append(contentsOf: [0x1b, UInt8(ascii: "\\")])
            start = end
        }
        return out
    }

    private static func pngData(_ image: CGImage) throws -> Data {
        let data = NSMutableData()
        guard let destination = CGImageDestinationCreateWithData(data, UTType.png.identifier as CFString, 1, nil) else {
            throw FrameError.encode
        }
        CGImageDestinationAddImage(destination, image, nil)
        guard CGImageDestinationFinalize(destination) else { throw FrameError.encode }
        return data as Data
    }

    private static func rgba(_ image: CGImage) throws -> [UInt8] {
        var pixels = [UInt8](repeating: 0, count: image.width * image.height * 4)
        let drawn = pixels.withUnsafeMutableBytes { buffer -> Bool in
            guard let space = CGColorSpace(name: CGColorSpace.sRGB),
                  let context = CGContext(
                      data: buffer.baseAddress, width: image.width, height: image.height,
                      bitsPerComponent: 8, bytesPerRow: image.width * 4, space: space,
                      bitmapInfo: CGImageAlphaInfo.premultipliedLast.rawValue
                  ) else { return false }
            context.draw(image, in: CGRect(x: 0, y: 0, width: image.width, height: image.height))
            return true
        }
        guard drawn else { throw FrameError.encode }
        return pixels
    }
}
