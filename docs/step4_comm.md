# ステップ④ コア1の通信（Wi-Fi・USB）と本体ファーム drone_fw

決定: 2026-11-30（オーナー承認）。architecture.md 5章 #21 #22 の答え。ワイヤ形式の変換は `firmware/src/comm_wire.c`（純粋C、ホストで試験）、
SDK に触る通信本体は `firmware/src/port_pico/comm_core1_pico.c`、本体は `firmware/apps/drone_fw.c`、確認用スクリプトは `tools/comm_check.py`（Mac）。

## 1. 全体

```
 Mac（操縦アプリ / comm_check.py）                          Pico 2 W
   操縦・見ているだけ ── UDP 47001 ──▶ コア1 ─ mailbox / ipc_flags ─▶ コア0（制御ループ）
   ログを受ける      ◀── UDP 47002 ── コア1 ◀─ ipc_log_pop ───────── コア0
   設定・読み出し    ◀─▶ TCP 47003 ── コア1 ─ コマンドキュー／返信キュー ─ コア0
```

| ポート | 向き | 内容 |
| --- | --- | --- |
| UDP 47001 | Mac → Pico | 操縦（種類1）、見ているだけ（種類3） |
| UDP 47002 | Pico → Mac | ログ（種類2） |
| TCP 47003 | Mac ⇄ Pico | 設定（Pico がサーバ。同時に1クライアント。2つ目は断る） |

- Wi-Fi はステーション（家のルーターにつなぐ）。IP はルーター側で固定し、Pico は DHCP のまま。AP は今回作らない。
  Wi-Fi への接続は `comm_core1_pico.c` の「Wi-Fi」の節（`wifi_start` / `wifi_service` など）にまとめてあり、AP にするときはそこだけ替える。
- コア1は `pico_cyw43_arch_lwip_poll`。ループで `cyw43_arch_poll()` を回し、lwIP のコールバックはすべてコア1のループの中で走る（割り込みを使う background 版にしない）。
- ログの送り先 = 「最後に有効な種類1か種類3を送ってきた相手のIP」の 47002。まだ誰からも来ていなければ送らない（取り出して捨て、数える）。
- 通信途絶の判定はコア0の仕事（コア1が止まっても止められるように）。種類3は mailbox に書かないので、途絶の判定には数えない。

## 2. UDP の共通

- リトルエンディアン。構造体をそのまま送らず、項目を1つずつ詰める（すき間なし）。
- 先頭4バイト: 目印 `0x44 0x31`（"D1"）、版 u8 = 1、種類 u8（1=操縦、2=ログ、3=見ているだけ）。
- 末尾 CRC-32（IEEE。Python の `zlib.crc32` と同じ: 反転多項式 0xEDB88320、初期値 0xFFFFFFFF、最後に 0xFFFFFFFF で XOR）。範囲は先頭から CRC の手前まで。"123456789" → 0xCBF43926。
- 受信側は 長さ・目印・版・種類・CRC のどれかが合わなければ捨てて、種類ごとに数える（USB表示の `bad(c/w/o)` = 操縦 / 見ているだけ / それ以外）。

### 種類1 操縦（Mac → Pico、32B）

| 位置 | 型 | 内容 |
| --- | --- | --- |
| 0 | 4B | ヘッダ（`44 31 01 01`） |
| 4 | u32 | packet_seq |
| 8 | f32 | roll [rad] |
| 12 | f32 | pitch [rad] |
| 16 | f32 | yaw [rad] |
| 20 | f32 | throttle 0..1 |
| 24 | u32 | flags: bit0 ARM_REQ、bit1 DISARM、bit2 ESTOP、bit3 TAKEOVER_PID（`CTRL_FLAG_*`） |
| 28 | u32 | crc32 |

- roll/pitch/yaw/throttle のどれかが有限でない（NaN・inf）なら不正として捨てる。
- 受けたら: 送り先IPを記録 → packet_seq を判定し、受け入れるものだけコア1の割り込みを止めて `mailbox_write` → ESTOP 旗があれば `ipc_flags_request_estop`、DISARM 旗があれば `ipc_flags_request_disarm`（`sim/c/fcsim.c` と同じ考え方）。
- packet_seq の判定（提案。`src/ctrl_seq.c`、ホストで試験済み）: 前より新しい番号だけ受け入れる。前と同じ番号（dup）と、100 以内で古い番号（old、順番の入れ替わり）は捨てる。
  100 より大きく戻ったとき、または最後に受け入れてから 250ms（仮）たったときは、送り側が起動し直したとみなして受け入れる。
  ESTOP・DISARM の旗は安全側なので、捨てるパケットに付いていても伝える。
  理由: 実機で同じパケットが 8〜9 秒に1回、2回届いていた。Mac は1回しか送っていない（tcpdump で確認、2026-12-03）ので、Wi-Fi の途中（ルーターか Pico の Wi-Fi チップ）で重なっている。どこかは分かっていない。
  送り側をすぐ起動し直すと（番号が少ししか戻らない）、最初の 250ms ほどは古い番号として捨てる。

### 種類3 見ているだけ（Mac → Pico、12B）

| 位置 | 型 | 内容 |
| --- | --- | --- |
| 0 | 4B | ヘッダ（`44 31 01 03`） |
| 4 | u32 | seq |
| 8 | u32 | crc32 |

送り先IPの記録にだけ使う。mailbox には書かない。Mac は操縦を送っていない間だけ 5Hz で送る。

### 種類2 ログ（Pico → Mac、8 + 102×件数 + 4 B。8件で 828B）

| 位置 | 型 | 内容 |
| --- | --- | --- |
| 0 | 4B | ヘッダ（`44 31 01 02`） |
| 4 | u8 | 件数（1〜8） |
| 5〜7 | u8×3 | 予備（0） |
| 8 から | 102B × 件数 | レコード |
| 最後 | u32 | crc32 |

レコード（102B。`log_record_t` と同じ順）:

| 位置 | 型 | 項目 |
| --- | --- | --- |
| 0 | u32 | seq（積んだ／捨てた記録にだけ進む。欠落は seq の飛びで分かる） |
| 4 | u32 | cycle_start_us（INT1時刻の下位32bit。PC側でラップを展開） |
| 8 | u32 | dropped_total（これまでに捨てた数） |
| 12 | u16 | wake_latency_us |
| 14 | u16 | proc_us |
| 16 | u16 | policy_us |
| 18 | u16 | battery_mv |
| 20 | u16 | int1_missed |
| 22 | u8 | fifo_words |
| 23 | u8 | state（0 BOOT, 1 WAIT_COMM, 2 STANDBY, 3 FLIGHT, 4 EMERGENCY_DESCENT, 5 EMERGENCY_STOP） |
| 24 | u8 | estop_reason |
| 25 | u8 | descent_reason |
| 26 | u8 | active_controller（0 PID, 1 方策） |
| 27 | u8 | takeover_reason |
| 28 | u8 | flags（LOG_FLAG_*: bit0 MOTORS_ON, bit1 MIXER_SATURATED, bit2 FIFO_OVERRUN, bit3 FIFO_TRUNCATED, bit4 POLICY_ACTIVE, bit5 CMD_DROPPED） |
| 29 | u8 | reserved |
| 30 | f32×3 | attitude（roll, pitch, yaw）[rad] |
| 42 | f32×3 | rate [rad/s] |
| 54 | f32×3 | target_att |
| 66 | f32 | target_thrust |
| 70 | f32×4 | output（推力, トルク3） |
| 86 | f32×4 | duty（M1..M4） |

Python なら `struct.unpack("<3I5H8B18f", record)`（`tools/comm_check.py` の `decode_log_record`）。

まとめ方（提案）: コア1は `ipc_log_pop` で取り出し、8件たまるか、最初の1件から 20ms 経ったら送る。

### ログの間引き

パラメータ `log_every_n`（ID 150、1〜100、既定1）。間引きはコア0で行う: `control_loop` が「周期番号 % log_every_n == 0」の周期だけ `ipc_log_push` する。
seq は積んだ／捨てた記録にだけ進むので、間引いた周期では進まず、PC側の欠落検出（seq の飛び）はそのまま使える。
940Hz × 102B ≒ 96KB/s（1件ごとの UDP は 8 件まとめるので約 117 パケット/s）。帯域が足りなければ 2〜4 にする。

## 3. 設定TCP（47003）

- フレーム: 長さ u16（この後ろのバイト数）＋本体。CRC は付けない。**返信も同じフレーム**（長さ u16 + 12B = 14B）。
- 不正なフレーム（長さ 0、長さが 512B 超、長さが種類と合わない、未知の type）を受けたら接続を閉じる。
- type の値は `cmd_type_t` と同じ。変更系（1〜4）は飛行指示待機（STANDBY）のときだけ受け付け、それ以外は REJECTED_STATE。GET_PARAM（5）は状態に関係なく受け付ける。

要求（Mac → Pico、本体）:

| type | 名前 | 長さ | 配置 |
| --- | --- | --- | --- |
| 1 | SET_PARAM | 12B | type u8, 予備 u8, param_id u16, request_id u32, value f32 |
| 2 | SELECT_CONTROLLER | 12B | type u8, 予備 u8×3, request_id u32, controller_id u32（0 PID, 1 方策） |
| 3 | POLICY_CHUNK | 12+4×count B | type u8, 予備 u8, count u16（1〜48）, request_id u32, offset_floats u32, data f32×count |
| 4 | POLICY_COMMIT | 16B | type u8, 予備 u8×3, request_id u32, crc32 u32, activation u32 |
| 5 | GET_PARAM | 8B | type u8, 予備 u8, param_id u16, request_id u32 |

返信（Pico → Mac、本体 12B）: `type u8 = 0x80, result u8, param_id u16, request_id u32, value f32`。

- result は `cmd_result_t`: 0 ACCEPTED、1 REJECTED_STATE（待機でない）、2 REJECTED_INVALID（範囲外・未知ID・CRC不一致など）、3 REJECTED_BUSY。
- SET_PARAM と GET_PARAM の返信は、param_id と「処理後の機体の今の値」を value に入れる（拒否でも今の値）。未知IDの GET は REJECTED_INVALID・value 0。それ以外のコマンドは param_id 0・value 0。
- 方策の重み（POLICY_CHUNK / COMMIT）は、方策の実装（`controller_policy.c`）が入るまで、待機でも REJECTED_INVALID を返す。
- コア0が処理するのは1周期に最大4件（`IPC_CMD_MAX_PER_CYCLE`）。コア1は、コマンドキューが満杯なら1件を手元に保留して次のループで再試行する（その間 TCP の読み込みは止まるが、UDP と Wi-Fi の処理は止まらない）。
- 接続が切れたら、保留中の1件と、返信キューに残った返信は捨てる。相手が消えたまま接続が残らないよう、TCP keepalive（10秒無通信→2秒おき3回）を入れてある。

## 4. パラメータID表

SET_PARAM / GET_PARAM の `param_id`。整数の項目も float で受け渡し、整数でない値・負の値・範囲外は REJECTED_INVALID（値は元のまま）。
変更は「変更後の写しを `params_validate` して、通ったときだけ反映」。含めないもの: version、policy_norm、imu_mount、airframe.mixer_sign（符号表。確定済み）。
単位は params.h のとおり（角度 rad、角速度 rad/s、推力 g、時間は項目名の ms/us/s）。既定値は仮。

### PID（`pid.angle[軸]` 外側 / `pid.rate[軸]` 内側）

ID = 外側は `1 + 軸×6 + 項目`、内側は `20 + 軸×6 + 項目`。軸 = roll 0 / pitch 1 / yaw 2。項目 = kp 0 / ki 1 / kd 2 / i_limit 3 / out_limit 4 / d_lpf_hz 5。
条件: すべて 0 以上。`i_limit <= out_limit`。

| 軸 | 外側 angle: kp ki kd i_limit out_limit d_lpf_hz | 内側 rate: kp ki kd i_limit out_limit d_lpf_hz |
| --- | --- | --- |
| roll | 1 2 3 4 5 6 | 20 21 22 23 24 25 |
| pitch | 7 8 9 10 11 12 | 26 27 28 29 30 31 |
| yaw | 13 14 15 16 17 18 | 32 33 34 35 36 37 |

既定値: 外側 roll/pitch = 4, 0, 0, 0, 3, 0、外側 yaw = 2, 0, 0, 0, 1.5, 0。内側 roll/pitch = 0.8, 1, 0, 1, 6, 50、内側 yaw = 0.5, 0.5, 0, 0.5, 3, 50。

### そのほか

| ID | 項目 | 型 | 既定 | 条件 |
| --- | --- | --- | --- | --- |
| 38 | pid.i_enable_thrust_g | f32 | 9 | 0以上 |
| 40 | attitude.tau_s | f32 | 2 | > 0 |
| 41 | attitude.still_gyro_std_rps | f32 | 0.02 | 0以上 |
| 42 | attitude.still_gyro_abs_max_rps | f32 | 0.1 | 0以上 |
| 43 | attitude.still_accel_tol_g | f32 | 0.05 | 0以上 |
| 44 | attitude.still_hold_ms | u32 | 1000 | 整数 |
| 45 | attitude.still_window_s | f32 | 0.25 | > 0 |
| 46 | attitude.bias_tau_s | f32 | 1 | > 0 |
| 50 | airframe.thrust_k_g_per_vduty | f32 | 9.4 | > 0 |
| 51 | airframe.voltage_min_calc_v | f32 | 3 | > 0 |
| 52 | airframe.throttle_full_thrust_g | f32 | 28 | 0以上 |
| 53 | airframe.duty_max | f32 | 0.6 | 0 < x <= 1 |
| 100 | guard.tilt_takeover_rad | f32 | 0.5236 | 0 < x < tilt_estop_rad |
| 101 | safety.tilt_estop_rad | f32 | 1.0472 | 0 < x <= π |
| 102 | safety.comm_timeout_ms | u32 | 500 | 整数、> 0 |
| 103 | safety.imu_timeout_us | u32 | 5000 | 整数、> 0 |
| 104 | safety.wdt_timeout_ms | u32 | 100 | 整数、>= 20（WDT は次の起動から有効） |
| 105 | safety.arm_level_tol_rad | f32 | 0.1745 | > 0 |
| 106 | safety.arm_throttle_tol | f32 | 0.05 | 0以上 |
| 107 | safety.idle_throttle | f32 | 0.05 | 0 <= x < 1 |
| 110 | guard.rate_takeover_rps | f32 | 8 | > 0 |
| 111 | guard.policy_sat_ratio | f32 | 0.95 | 0 < x <= 1 |
| 112 | guard.policy_sat_cycles | u16 | 50 | 整数、1〜65535 |
| 113 | guard.policy_budget_us | u32 | 600 | 整数、> 0 |
| 120 | battery.v_low | f32 | 3.6 | v_min <= x <= v_max |
| 121 | battery.adc_divider_ratio | f32 | 2 | > 0 |
| 122 | battery.lpf_tau_s | f32 | 1 | > 0 |
| 123 | battery.adc_vref_v | f32 | 3.3 | > 0 |
| 124 | battery.v_max | f32 | 4.35 | v_min < v_max、v_low <= v_max |
| 125 | battery.v_min | f32 | 3.5 | v_min < v_max、v_min <= v_low |
| 126 | battery.low_hold_ms | u32 | 500 | 整数 |
| 130 | descent.thrust_ratio | f32 | 0.9 | 0 < x <= 1 |
| 131 | descent.max_time_ms | u32 | 3000 | 整数、> 0 |
| 132 | descent.shock_g | f32 | 3 | 0以上 |
| 133 | descent.quiet_rate_rps | f32 | 0.3 | 0以上 |
| 134 | descent.quiet_accel_tol_g | f32 | 0.1 | 0以上 |
| 135 | descent.quiet_hold_ms | u32 | 500 | 整数 |
| 140 | gyro_filter.cutoff_hz | f32 | 80 | 0〜1000（0で無し） |
| 150 | comm.log_every_n | u32 | 1 | 整数、1〜100 |

注: u32 の項目を float で受け渡すので、2^24（約1677万）を超える値は GET で丸まって見える（実用上の値は範囲内）。

## 5. ビルド

### Wi-Fi の接続情報

```sh
cp firmware/wifi_secrets.cmake.example firmware/wifi_secrets.cmake   # 自分のSSIDとパスワードを書く
```

- `firmware/wifi_secrets.cmake` は `.gitignore` 済み（コミットしない）。見本の `wifi_secrets.cmake.example` だけをコミットする。
- SSID・パスワードは `comm_core1_pico.c` にだけ compile definition で渡る。使えない文字: `" \ ; $` ` #`（使うと CMake が WARNING を出し drone_fw を作らない）。
- ファイルが無いときは `drone_fw` だけ作らず、CMake が WARNING で理由と作り方を出す。ほかの試験アプリ（imu_fifo_test, control_bench, loop_bench, motor_test）は今までどおりビルドできる。
- ビルドのフォルダ（`build/`）の中に値が残る（`.gitignore` 済み）。人に渡さないこと。

### ビルドとモーターの option

```sh
export PICO_SDK_PATH=/path/to/pico-sdk
cmake -S firmware -B firmware/build -G Ninja            # PICO_BOARD は pico2_w（CMakeLists.txt で指定済み）
cmake --build firmware/build --target drone_fw          # firmware/build/drone_fw.uf2
```

- `-DFC_PWM_ENABLE=ON`（既定 OFF）: OFF のときは `control_loop_init` の後に `motor_output_enabled = false` にして、飛行中の状態でもピンには0のまま（デューティは計算してログに出る）。
  ON は CMake が WARNING を出す。**プロペラを外し、電源の電流制限（6A以下）をかけてから**。ブレッドボードの確認は OFF のまま行う。
- コア1のスタックは `drone_fw.c` で 8KB を自前に取る（SDK 既定のスクラッチ領域は4KBまで）。
- lwIP の設定は `firmware/lwip/lwipopts.h`（自分で書いた最小構成）。

### 起動の順（drone_fw.c）

`stdio_init_all`（USB）→ `params_set_defaults` → `params_validate`（失敗なら止まる）→ `ipc_init` → コア1を起動 → `control_loop_init` → `control_loop_run`。
WDT は `control_loop_init` の最後で始まり、餌やりはコア0だけ。コア0は printf しない（printf はコア1だけ）。

**USB の初期化はコア0**（2026-12-02、実機で判明）: Pico SDK 2.3.1 の `stdio_usb_init()` は、既定のタイマー（default alarm pool）を持つコア＝コア0 以外で呼ぶと、何もせずに `false` を返す（`pico_stdio_usb/stdio_usb.c`）。最初はコア1で呼んでいたため USB が出なかった。
そのため USB の割り込みと TinyUSB の処理（`tud_task`、約1msごと）はコア0で走る。これは `loop_bench`・`control_bench` と同じ条件で、処理時間の実測（平均192µs・最大333µs）にはもう入っている。ログの `wake_latency_us` と `proc_us` を `loop_bench` のときと比べて確かめる。

### 制御のコードをRAMに置く（決定 2026-12-05）

`drone_fw` では、`fc_core` と `fc_port_pico` のコードと定数をフラッシュでなくRAMに置く（`firmware/linker/hot_ram/`。ほかの試験アプリは今までどおりフラッシュ）。
フラッシュに置くと、コア1の Wi-Fi の処理とフラッシュのキャッシュを取り合い、コア0の `proc_us` が延びる。
実測（2026-12-05、STANDBY、操縦 50Hz・ログ毎周期、各30秒×2回）:

| 置き場所 | `proc_us` の平均 | 最大 |
|---|---|---|
| 全部フラッシュ（それまで） | 243µs | 536µs |
| `fc_core` と `fc_port_pico` をRAM（採用） | 201µs | 261µs |
| さらに SDK の割り込み・タイマー・USB・数学関数もRAM | 200µs | 204µs |

### USB の表示（コア1、1秒に1回）

```
[comm 12s] wifi=up ip=192.168.1.50 rssi=-68 loopmax=2100us loops=52000 boot(loopmax/stall/usbmax)=21ms/0/1ms | rx ctrl=600 dup=1 old=0 gap=0 dtmax=26ms watch=60 bad(c/w/o)=0/0/0 | log sent=11200 pkts=1400 drop(nodest/send)=3/0 q_drop=0 dest=192.168.1.20 | tcp idle acc=1 ref=0 cmd=2 rep=2 repdrop=0 bad=0
```

wifi の状態（down / join / noip / up / fail / nonet(ssid?) / badauth）、IP、Pico が受けている電波の強さ（rssi、dBm。読めなければ 0）、
コア1のループの重さ（提案・調査用）: その1秒のループ1回の最大時間（loopmax）とループの回数（loops）。`boot(loopmax/stall/usbmax)` は起動からの累計で、0 に戻さない: ループ1回の最大時間、100ms（仮）を超えた回数、この表示の printf にかかった最大時間。
`cyw43_arch_init` の間は数えない。USB のポートを開いたまま読まないと printf は約 20ms 待つ（`PICO_STDIO_USB_STDOUT_TIMEOUT_US`）。usbmax が小さいのに stall が増えれば Wi-Fi の送信待ちなどほかの所を疑う。
受信数（操縦・見ているだけ）、
操縦パケットの packet_seq の判定（提案。種類1の節）: 同じ番号なので捨てた数（dup）、少し古い番号なので捨てた数（old）、番号の飛びの合計（gap）、その1秒の受信間隔の最大（dtmax。捨てたものも含めて届いた全部で測る）、
不正数（種類ごと）、送ったログ件数・パケット数、捨てたログ（送り先なし / 送れず）、
コア0側のキューで捨てた数（q_drop）、ログの送り先、TCP（接続中か、受けた接続・断った接続・積んだコマンド・返信・捨てた返信・不正で閉じた回数）。
リンクが落ちたら 5 秒おき（IP待ちは 20 秒）で再接続する。

## 6. ブレッドボードでの確認手順

前提: ブレッドボードの機体（IMU付き。電池なしでよい。モーターは接続しない、または FC_PWM_ENABLE=OFF）。Mac と機体は同じルーターにつなぐ。
コア1が別のコアで動くので、IMU が無くても通信だけなら確認できるが、状態遷移まで見るには IMU が要る。

Mac の準備（確認の前に毎回）:

- **AWDL を止める**: `sudo ifconfig awdl0 down`。止まっていれば `ifconfig awdl0` の flags に `UP` が無い。終わったら `sudo ifconfig awdl0 up` で戻す（止めている間は AirDrop が使えない）。
  AWDL は AirDrop・Handoff などで使う無線で、動いていると Mac の Wi-Fi が時々 100ms ほど遅れる。
  実測（2026-12-03）: 止める前は Mac→ルーターの ping の p99 が 100ms、Mac→機体が 137ms。止めた後はルーター 3.6ms、機体 11.5ms。
  AirDrop・Handoff を使ったときや、Mac を再起動したときに自動で戻る。何も使っていなくても十数分で戻っていたことがある（2026-12-03）ので、確認を始める直前に毎回確かめる。
- **スリープを止める**: Mac を電源アダプタにつなぎ、長い確認は `caffeinate -dis <コマンド>` で走らせる。
  電池で動かしていると、画面が消えた後に Mac がスリープし、その間は操縦もログも止まる（10 分の確認が途中で無効になった）。
- 47001〜47003 番を使うほかのプログラム（地上局の偽の機体など）を止めておく。動いていると、ログが混ざる。

ルーターの準備（一度だけ。家のルーター TP-Link Archer AX20 V3 の例）:

- **2.4GHz のチャンネルを固定する**（自動にしない）。近くで使われていない 1・6・11ch のどれかにする。Pico 2 W の Wi-Fi（CYW43439）は 2.4GHz だけを使う。
  12・13ch は選ばない（Pico の国コードが SDK 既定のままで、12・13ch につながらないおそれがある。7章）。
- **2.4GHz のチャンネル幅を 20MHz に固定する**。Pico は 20MHz で通信するので、40MHz にしても速くならず、近所と重なる量だけが増える。
- 実測（2026-12-03、AWDL を止めた Mac から 10 分、操縦 50Hz・ログ毎周期）:

  | ルーターの 2.4GHz | ログの欠落率 | 操縦の受信間隔の最大（dtmax） | ping 機体の p99 |
  |---|---|---|---|
  | チャンネル自動・幅自動（買ったまま） | 1.41% | 160ms（約11秒ごとに約5秒、150ms ほど止まった） | 90ms |
  | 11ch・20MHz | 0.32% | 45ms | 11ms |

  自動のときに止まった理由は、ルーターのチャンネル選びの見回り（スキャン）と推測している（確かめてはいない）。
- 2.4GHz と 5GHz を同じ名前にして振り分ける機能（Smart Connect など）はオンのままで、上の結果が出た。

1. **USB の表示を見る**: `drone_fw.uf2` を書き込み、USB シリアルで 1 秒ごとの行を見る。`wifi=up` と IP が出る（`nonet` は SSID の誤り、`badauth` はパスワードの誤り）。IP をメモする（ルーターで固定する）。
   最初は `dest=-` で、ログは `drop(nodest)` に数えられる。
2. **watch**: Mac で `python3 tools/comm_check.py watch --host <機体のIP>`。1秒ごとに 受信件数/秒・欠落（gap）・dropped_total・状態・電池mV・proc_us が出る。
   USB 表示の `watch=` が 5/秒で増え、`dest=` が Mac のIPになる。状態は WAIT_COMM のまま（種類3は通信に数えない）。
3. **control**: watch を止めて `python3 tools/comm_check.py control --host <機体のIP>`。50Hz の操縦（スロットル0・旗なし）。USB の `ctrl=` が約50/秒で増え、状態が WAIT_COMM → STANDBY になる。
4. **get / set**: `python3 tools/comm_check.py get --host <IP> 102`（`value=500.0`）。`set --host <IP> 102 800` は STANDBY のとき ACCEPTED、`get` で 800。範囲外（`set ... 102 0`）は REJECTED_INVALID で値は元のまま。未知ID（`get ... 9999`）は REJECTED_INVALID・value 0。
   `set ... 150 4` でログの間引き（recv が約1/4になり、gap は増えない）。2つ目の接続（別ターミナルで `nc <IP> 47003` を開いたまま get）は断られる。
5. **通信待機に戻る**: control を止める（Ctrl-C）。comm_timeout_ms（500ms）後、STANDBY から WAIT_COMM に戻ることを watch の state で確認（待機中の途絶は通信待機へ戻す。architecture.md #20）。
6. **ESTOP**: `python3 tools/comm_check.py control --host <IP> --estop`。state が EMERGENCY_STOP になり、control を止めても戻らない（電源の入れ直しまで）。
   ※ ESTOP のあとは電源を入れ直す。

### 合格条件の案

- Wi-Fi 接続から IP 表示まで 15 秒以内。リンクを落として戻すと自動で再接続する。
- ログ受信（既定 log_every_n=1、約 940 件/秒を 10 分）: 欠落率（gap / 受信 + gap）が 1% 未満。`q_drop`（コア0のキューで捨てた数）は 0 のまま。
  欠落が出るなら、まず `log_every_n` を 2〜4 にして切り分ける。
- 操縦 50Hz を 10 分: 不正数（`bad`）が 0、`ctrl=` が欠けない。Wi-Fi の遅れ（ping の p99）が 50ms 未満。
- 操縦を止めてから状態が STANDBY → WAIT_COMM に戻るまでの時間が comm_timeout_ms ＋ 50ms 以内。
- get / set の往復が 200ms 以内。範囲外・未知IDの拒否、2つ目の接続の拒否ができる。
- ESTOP の旗を送ってから EMERGENCY_STOP になるまで 100ms 以内（ログの state で確認）。
- コア1の通信が重くても、コア0の proc_us・over_budget が通信なしのとき（loop_bench）と変わらない。

## 7. 決めたこと（提案）と今後

- 返信も長さ u16 のフレームにした（TCP のバイト列から取り出すため）。
- 不正な TCP フレームを受けたら、保留中の1件ごと接続を閉じる。
- 2つ目の接続は accept した直後に捨てる（TCP RST）。
- 操縦パケットは packet_seq が新しいものだけメールボックスに書く（同じ・少し古い番号は捨てる。旗は伝える）。範囲 100・待ち 250ms は仮。
- keepalive、再接続の間隔（5秒／IP待ち20秒）、USB 表示の形、コア1のスタック 8KB は実装上の提案。
- 国コードは SDK 既定（`cyw43_arch_init`）のまま。日本のチャネル設定が必要なら `cyw43_arch_init_with_country` に替える。
- Wi-Fi の認証は WPA2-AES-PSK 固定。
- 永続化（フラッシュ）は未決（architecture.md #23）。起動のたびに既定値＋TCPで設定する。
