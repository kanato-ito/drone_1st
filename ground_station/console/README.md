# 操縦アプリの画面（drone_console）

Ghostty の中で動くコンソールアプリ。通信係（GSLink）を起動し、機体の状態を見せる。C++20。
決定事項は Claude Doc「操縦アプリ 設計メモ」にある。画面は Flight（操縦）・Params（パラメータ）・Settings（機体の IP）の3つ。

- 文字の画面：[FTXUI](https://github.com/ArthurSonzogni/FTXUI) v7.0.3
- JSON：[nlohmann/json](https://github.com/nlohmann/json) v3.12.0
- 計器の絵：macOS の Core Graphics と Core Text。[kitty の方式](https://sw.kovidgoyal.net/kitty/graphics-protocol/)と共有メモリで、ターミナルの中に出す

ライブラリ2つは、CMake が決まった版を取ってくる（中身のハッシュも確かめる）。

## ビルドと起動

CMake と Ninja は、Pico の開発用に入っているもの（`~/.pico-sdk`）でよい。

```
cd ground_station
swift build                     # 通信係（GSLink）とにせの機体（FakeDrone）

cd console
CMAKE=~/.pico-sdk/cmake/v4.3.4/CMake.app/Contents/bin/cmake
NINJA=~/.pico-sdk/ninja/v1.13.2/ninja
$CMAKE -S . -B build -G Ninja -DCMAKE_MAKE_PROGRAM=$NINJA
$CMAKE --build build
build/console_tests             # 試験
build/drone_console             # Ctrl+C で終わる
```

| 引数 | 意味 |
| --- | --- |
| `--drone 192.168.1.50` | 機体の IP。渡すと覚え、次からは省ける。始めは 127.0.0.1（にせの機体） |
| `--link 場所/GSLink` | 通信係の場所。省くと `ground_station/.build` の debug と release の新しいほう |

機体なしで試すときは、別のターミナルで `ground_station/.build/debug/FakeDrone` を動かしておく。
同時に開ける画面は1つだけ（状態を受けるポートが1つだけなので）。

メモリの間違いを見つけるビルド（ASan と UBSan）は、`-B build-asan -DSANITIZE=ON` で別に作る。

## 起動画面

起動すると、ロゴの下で飛行前の点検が進む。全部済むと、ロゴがつぶれて線になり、姿勢計の水平線になって Flight の画面が開く（2.05 秒）。
見た目と時間割は Claude Doc「DRONE C 起動画面 実装仕様書」による。名前「DRONE C」は仮で、変えるときは `src/boot_painter.hpp` の `kLogo` だけを書きかえる。

| 項目 | 合格の条件（提案） |
| --- | --- |
| link app | 通信係の知らせが届いている |
| gamepad / sticks | コントローラーがつながり、スティックが中央（±0.10）にある |
| e-stop | 非常停止を送り続けていない |
| drone | 機体の IP があり、ログが 0.2 秒以内に届いている |
| imu | 機体の状態が BOOT でも ESTOP でもない |
| params | パラメータを全部読めた |
| battery | 電圧が届いた。低いときは `[!!]` で知らせるが、先へは進む |
| motors / standby | モーターが止まっていて、STANDBY になっている |

- 上から順に確かめ、1項目に 0.15 秒は見せる。2秒進まなければ、理由を日本語で出す。
- 機体が無くても使えるように、いつでも飛ばせる：Enter か 1（コントローラーは RB）で Flight、2 で Params、3 で Settings。ほかのキーは効かない（Ctrl+C は効く）。
- 飛行中かもしれないとき・非常停止・通信係を起動できないときは、すぐふだんの画面にする。切り替わりの途中で点検の条件が崩れたときも同じ。
- **点検は画面の表示だけ。** 飛ばしても通っても、アームできるかどうかは変わらない（決めるのは機体）。

## キー

| キー | 動き |
| --- | --- |
| 1 / 2 / 3 | Flight / Params / Settings の画面 |
| r | 飛行の記録の開始・停止 |
| c | 非常停止の旗を下ろす（送信中のときだけ効く）。このあと機体の電源を入れ直す |
| d | Flight で、細かい数字を出す・しまう |
| Ctrl+C | 終わる。飛行中かもしれないときは確認を出し、3秒以内にもう一度押すと終わる |

操縦と非常停止はコントローラーで行う（[ground_station の README](../README.md)）。
画面の操作もできる：

| コントローラー | 動き |
| --- | --- |
| RB | 次の画面（Flight → Params → Settings → Flight） |
| 十字キー | Params の欄を選ぶ（矢印キーと同じ）。送る前の確認と組の一覧では、上下で行を送る |
| RT / LT | Params の値を + / - と同じ刻みで増やす / 減らす |
| A | Params で、変わる値の確認を出す（`s` と同じ）。確認が出てからもう一度押すと送る |
| X | 送る前の確認をやめる |

- 十字キーと RT/LT は、押し続けると 0.4 秒後から 0.1 秒ごとにくり返す（提案）。
- **B は画面の操作には使わない。どの画面でも、いつでも非常停止。**
- Params を開いている間、A はアームにならない（通信係が、操縦と画面のどちらか一方だけに渡す）。アームは Flight か Settings で行う。A を押したまま画面を替えたら、一度離すまでどちらにも効かない。
- Params を開いたまま画面が 0.3 秒以上固まると、A はどちらにも効かなくなる（アームにもならない）。画面が動き出せば元に戻る。
- X は、どの画面でも機体へディスアームを送る。確認を出せる STANDBY では、機体で何も起きない。
- 確認が出てから 0.5 秒の間は、A を押しても送らない（うっかり2度押しで、中身を見ずに送らないため）。押しっぱなしでも送らない。
- 数字の入力・元に戻す・保存・読み込みは、キーボードだけでできる。文字の入力中と上書きの確認中は、コントローラーは画面に効かない。
- つながった直後や通信係の知らせが途切れたあとは、ボタンを一度離すまで効かない。
- Ghostty が前に出ていなくても効く（操縦と同じ）。

Params の画面：

| キー | 動き |
| --- | --- |
| 矢印 | 欄を選ぶ。← と → は行をまたぐ（右端で → なら次の行の左端、左端で ← なら前の行の右端） |
| Enter | 値の入力を始める・決める。始めに文字を打つと丸ごと入れ替わり、Backspace なら元の値を直せる |
| Esc | 入力や確認をやめる |
| + / - | 項目ごとの刻み（`src/param_table.cpp`）で増減する |
| u / U | その欄を戻す / 全部戻す |
| s | 変わる値を並べて確かめる。Enter でまとめて送る |
| w / o | 値の組を保存する / 読み込む。読み込んでも欄に入るだけで、送らない |
| R | 機体から全部読み直す |
| a | 「機体が再起動し…」の知らせを消す |

- 変えられるのは、設定がつながっていて、機体が STANDBY のときだけ。
- 背景が付いている欄が、今変えられる欄。変えられないときは、背景が消えて文字が暗くなる。
- 選んでいる欄は、青で塗る（変えた値なら黄、条件に合わない値なら赤、変えられないときは灰色）。入力中は白で、打っている文字が欄の中にも出る。
- 欄の文字の色と印：黄は変えた値、赤は条件に合わない値、`~` は返事待ち、`✓` は受け付け、`×` は拒否、`?` は読めない。
- 文字の入力中と確認の間は、1/2/3 や r なども画面の操作にならない。Ctrl+C だけは、いつでも効く。

Settings の画面：Enter で機体の IP を入力する（空なら何も送らない）。f で 127.0.0.1（にせの機体）。飛行中は変えられない。

## 使うファイル

| 場所 | 中身 |
| --- | --- |
| `~/Library/Application Support/drone_console/settings.json` | 機体の IP |
| `~/Library/Logs/drone_console/gslink.log` | 通信係の出力。通信係を起動するたびに作り直す |
| `~/Documents/drone_logs/` | 飛行の記録（通信係が書く） |
| `~/Documents/drone_params/` | パラメータの値の組。消した Swift の画面で保存したものも読める |

## 読む順番

| ファイル | 役割 |
| --- | --- |
| `src/main.cpp`・`src/options.*`・`src/files.*` | 始める前の準備：引数、設定、通信係を探す |
| `src/app.*` | 1コマの流れ、キー、終わり方。中心になるところ |
| `src/quit_confirmation.hpp` | 飛行中に Ctrl+C を押したときの確認 |
| `src/boot.hpp`・`src/preflight.*`・`src/boot_timeline.*` | 起動画面の進み方：点検の判断と、切り替わりの時間割。端末にも時計にも触らない |
| `src/boot_screen.*`・`src/boot_painter.*`・`src/fade.*` | 起動画面を描く：文字、ロゴと線の絵、文字を薄くする飾り |
| `src/link_messages.hpp` | 通信係とやり取りする中身 |
| `src/link_client.*` | 通信係とのつなぎ：起動する、状態を受ける、指示を送る |
| `src/link_json.*`・`src/udp_socket.*`・`src/helper_process.*` | そのための部品：JSON、UDP、プロセス |
| `src/flight_view.*` | 状態の判定：理由と警告、表示灯、「ログなし」。端末にも時計にも触らない |
| `src/param_table.*` | パラメータの表：番号、名前、既定値、条件、+/- の刻み |
| `src/param_edits.*` | 書き換えた値の管理：変えた・合わない・返事待ち・拒否の判断 |
| `src/pad_input.*` | コントローラーのボタンを画面の操作に直す：押し続け、斜め、途切れたとき |
| `src/param_page.*`・`src/param_cursor.*`・`src/text_input.hpp` | Params のキーの動き。端末にも時計にも触らない |
| `src/param_set.*` | 値の組の保存と読み込み |
| `src/param_screen.*` | Params の画面を描く |
| `src/settings_page.*`・`src/settings_screen.*` | Settings のキーの動きと、描くところ |
| `src/layout.*`・`src/screen.*` | 窓に合わせた大きさと、画面全体の組み立て |
| `src/flight_panel.*`・`src/details.*`・`src/big_text.*`・`src/theme.hpp` | 右の欄、細かい数字、大きな数字、色 |
| `src/instruments.*`・`src/drawing.*`・`src/cg_types.hpp` | 計器の絵（姿勢計とヨーの帯）と、絵を描く共通の部品 |
| `src/image_sender.*`・`src/kitty.*`・`src/shared_memory.*` | 絵をターミナルへ送る |

試験は `tests/`。`tools/` は見た目を確かめる道具で、`tests/samples/` の JSON から画面を書き出す：

```
build/screen_text 90 48 tests/samples/status_flight.json details
build/snapshot tests/samples/status_flight.json 580 /tmp/flight.png
build/screen_text 122 36 tests/samples/status_flight.json boot=0.5       # 起動画面。点検が終わってから 0.5 秒
build/snapshot tests/samples/status_flight.json 122x36 /tmp/boot.png 0.9  # 同じく、ロゴと計器の絵
```

## 決まり

**FTXUI と絵を一緒に使う**

1. 書くスレッドは1つだけ。`ftxui::Loop` を自分で回し、1コマごとに「入力を読む → 文字を描く → 絵を送る」を順に行う。
2. 1コマぶんを同期更新（`ESC [ ? 2026 h` 〜 `l`）で囲む。途中の様子が画面に出ない。
3. 絵は文字のあとに、毎コマ送る。FTXUI は毎回すべての文字を書き直すが、絵が消えても同じコマの中で戻る。
4. 画像の返事を FTXUI に渡さない。中の文字をキー入力として届けてしまうので、`kitty::ReplyReader` で取り除く。

**通信係を残さない**

- 起動したときと1秒ごとに、自分のプロセスの番号（pid）を通信係に知らせる。通信係はそのプロセスを見張り、終わったら記録を閉じて自分も終わる。画面が突然落ちても残らない。
- 合図（SIGTERM・SIGHUP）で終わるときは、`ftxui::Loop` が壊れたところでプロセスも終わる。片づけはその前に `Cleanup`（app.cpp）で済ませる。

**JSON の形は Swift が決める**

- パラメータの表も、Swift の `ParamTable` が書き出した見本（`param_table.json`）と全項目を突き合わせる。ファームの表を変えたら、Swift と C++ の両方を直す。
- 値の組の見本2つだけは別。`param_set.json` は消した Swift の画面が保存した形で、前のファイルを読めることの確認に使う（作り直さない）。`param_set_cpp.json` は今の画面が書く形（`UPDATE_LINK_SAMPLES=1 build/console_tests` で作り直す）。
- 見本（`tests/samples/`）は Swift の試験 `LinkSampleTests` が書き出したもので、C++ の試験も同じファイルを使う。片方だけ変えると、どちらかの試験が落ちる。
- 形を変えたら、`UPDATE_LINK_SAMPLES=1 swift test --filter LinkSampleTests` で見本を作り直す。
