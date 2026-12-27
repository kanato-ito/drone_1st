# 試作：計器をターミナルの中で動かす（C++ 版）

操縦アプリの画面を C++ のコンソールアプリに作り直す前に、[Swift 版の試作](../AttitudeTerm/)と、読みやすさ・見た目・負荷を比べるためのもの。
姿勢はにせのデータで、機体にも通信係にもつながらない。結論が出たら消してよい。

- 文字の画面：[FTXUI](https://github.com/ArthurSonzogni/FTXUI) v7.0.3（CMake が取ってくる）
- 計器の絵：macOS の Core Graphics と Core Text
- 絵をターミナルに出す：[kitty の方式](https://sw.kovidgoyal.net/kitty/graphics-protocol/)と共有メモリ。Ghostty など対応したターミナルで動かす

## ビルドと起動

CMake と Ninja は、Pico の開発用に入っているもの（`~/.pico-sdk`）でよい。

```
cd ground_station/Prototypes/InstrumentTerm
CMAKE=~/.pico-sdk/cmake/v4.3.4/CMake.app/Contents/bin/cmake
NINJA=~/.pico-sdk/ninja/v1.13.2/ninja
$CMAKE -S . -B build -G Ninja -DCMAKE_MAKE_PROGRAM=$NINJA
$CMAKE --build build
build/instrument_tests          # 試験
build/InstrumentTerm            # Ctrl+C で終わる
build/InstrumentTerm --fps 60 --seconds 15 --report /tmp/cpp60.txt
```

メモリの間違いを見つけるビルド（ASan と UBSan）は、`-B build-asan -DSANITIZE=ON` で別に作る。

| キー | 動き |
| --- | --- |
| + / - | 速さを 10 枚/秒ずつ変える（測り直す） |
| 空白 | 一時停止 |
| Ctrl+C | 終わる（測った結果を出す） |

画面と結果の文字は、理由と警告は日本語、それ以外は英語にする。

## 読む順番

| ファイル | 役割 |
| --- | --- |
| `src/main.cpp` | 1コマの流れ、キー、終わり方。まずここから |
| `src/screen.*` | 文字の部分の組み立て（FTXUI）と、絵の大きさ |
| `src/big_text.*` | 3行ぶんの大きな数字 |
| `src/instruments.*` | 計器の絵（姿勢計とヨーの帯） |
| `src/image_sender.*` | 絵を送る、返事を待つ、古い絵を消す |
| `src/kitty.*` | 画像の命令の文字列と、返事の読み取り |
| `src/shared_memory.*`・`src/cg_types.hpp` | 使い終わったら自動で片づける入れ物 |
| `src/fake_flight.*`・`src/stats.*`・`src/options.*` | にせのデータ、測定、引数 |

## FTXUI と絵を一緒に使うための決まり

1. **書くスレッドは1つだけ。** `ftxui::Loop` を自分で回し、1コマごとに「入力を読む → 文字を描く → 絵を送る」を順に行う。
2. **1コマぶんを同期更新（`ESC [ ? 2026 h` 〜 `l`）で囲む。** 途中の様子が画面に出ない。
3. **絵は文字のあとに、毎コマ送る。** FTXUI は毎回すべての文字を書き直すが、絵が消えても同じコマの中で戻る。
4. **返事を FTXUI に渡さない。** FTXUI は画像の返事を知らず、中の文字（`=` など）をキー入力として届けてしまう。`kitty::ReplyReader` で集めて取り除く。
