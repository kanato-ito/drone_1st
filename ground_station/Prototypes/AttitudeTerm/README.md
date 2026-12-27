# 試作：姿勢計をターミナルの中で動かす

操縦アプリをコンソールアプリに作り直す前に、姿勢計の画像をターミナルの中で動かし続けられるかを確かめるもの。
姿勢計の下にはヨーの帯を出す。姿勢とヨーはにせのデータで、機体にも通信係にもつながらない。本番では使わないので、結論が出たら消してよい。

画像の表示には [kitty の方式](https://github.com/kovidgoyal/kitty/blob/master/docs/graphics-protocol.rst) を使うので、Ghostty など対応したターミナルで動かす（Mac 標準のターミナルでは動かない）。

```
cd ground_station/Prototypes/AttitudeTerm
swift build -c release
.build/release/AttitudeTerm                 # q で終わる
.build/release/AttitudeTerm --fps 60 --medium png --seconds 20 --report /tmp/png60.txt
```

| キー | 動き |
| --- | --- |
| m | 画像の渡し方を切り替える（shm：共有メモリ、png：文字列にして流す） |
| + / - | 速さを 10 枚/秒ずつ変える |
| 空白 | 一時停止 |
| q・Ctrl+C | 終わる（測った結果を出す） |

画面と結果の文字は、理由と警告は日本語、それ以外は英語にする。

「reply」（返事まで）は、書き始めてからターミナルが画像を受け取ったと返すまでの時間で、画面に映るまでの時間ではない。
