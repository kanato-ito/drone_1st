# sim — 実機前の確認用シミュレータ

ファームの制御のコード（`firmware/src` の純粋Cの部分）をそのままPCでビルドし、Julia の機体モデルにつないで、
プロペラを回す前に符号の誤り・外乱・積分ワインドアップ・ゲインの当たりを確かめる。
同じ機体モデルを、あとで強化学習にも使う。決まったことは設計メモ 6章「シミュレータ」と
Claude Doc「Julia×ドローン ロードマップ」。

正本は Julia 版（2026-12-27 決定）。Python 版（`fcsim/`・`tests/`）は答え合わせのために残してあり、このあと消す。

| 場所 | 中身 |
| --- | --- |
| `c/` | ポートの偽物と、外から呼ぶ入口（`fcsim.h`）。ファームと合わせて libfcsim になる |
| `src/firmware.jl` | libfcsim を `@ccall` で呼ぶ |
| `src/vehicle.jl` | 機体モデル（モーター・電池・剛体・床・IMU）とそのパラメータ |
| `src/bench.jl` | 姿勢を外から決めるだけの試験台（物理なし） |
| `src/simulation.jl` | 時間の進め方 |
| `src/scenarios.jl` | 4つの飛行の試験 |
| `c/link.c`、`src/ground_link.jl` | 操縦アプリとの通信（実機の `comm_core1_pico.c` の役） |
| `src/free_flight.jl`、`src/flight_view.jl` | 手で飛ばすときの時間の進め方と、高さと位置の表示 |
| `test/` | 試験 |
| `scripts/` | グラフを描く（CairoMakie を使うので、環境を分けてある） |
| `compare/` | Python 版との突き合わせ（Python 版と一緒に消す） |

## 使い方

Julia 1.11 以上（1.13.6 で確かめた）。リポジトリの一番上で:

```sh
# ファームのC（純粋な部分）とポートの偽物を共有ライブラリにする。ファームを変えたらもう一度
cmake -S sim -B sim/build -DCMAKE_BUILD_TYPE=Release
cmake --build sim/build

# 1回だけ: ライブラリを入れる（scripts はグラフ用で、初回は数分かかる）
julia --project=sim -e 'using Pkg; Pkg.instantiate()'
julia --project=sim/scripts -e 'using Pkg; Pkg.instantiate()'

# 試験（約30秒）
julia --project=sim -e 'using Pkg; Pkg.test()'

# 4つの飛行の試験を回して、グラフを sim/out/flight_*.png に書く。名前を渡すと1つだけ
julia --project=sim/scripts sim/scripts/flight.jl
julia --project=sim/scripts sim/scripts/flight.jl hover
```

Mac では `sim/build/libfcsim.dylib`、Linux では `libfcsim.so` ができる。別の場所のものを使うときは環境変数 `FCSIM_LIB`。

対話で試すとき（`julia --project=sim`）:

```julia
using DroneSim
using DroneSim: DroneParams, MotorParams
log = DroneSim.hover()                    # 1周期ごとの記録（Vector{Record}）
log[end].truth.pos_m                      # 本当の位置 [m]
log[end].fc.angle_rad                     # ファームが推定した姿勢 [rad]
DroneSim.hover(params = DroneParams(motor = MotorParams(k_q_m = 0.01)))   # 値を変えて飛ばす
```

## 操縦アプリで飛ばす

操縦アプリ（`ground_station/`）から見ると、シミュは本物の機体と同じに見える。アプリは変えなくてよい。
実機で試す前に、アプリの操作・ゲイン・手順をここで試せる。

```sh
# 1. シミュ（FakeDrone が動いていれば止める。同じポートを使う）
julia --project=sim sim/scripts/fly.jl

# 2. 別のターミナルで操縦アプリ。Settings の画面で機体の IP を 127.0.0.1 にする
ground_station/console/build/drone_console
```

- 操作は実機と同じ（`ground_station/README.md`）。浮くのはスロットル約 53%（1モーターあたり 14.9g）。
- 高さと位置は機体のログに無いので、シミュのターミナルに出る。左が高さの目盛り、右が真上から見た床。
  アプリのターミナルと並べて見る。高さも位置も自動では保たれない（実機と同じ）。
- 非常停止したら、アプリで c を押して旗を下ろし、シミュのターミナルで Enter（電源の入れ直し）。
  始めの位置に戻り、パラメータも既定値に戻る。Ctrl+C で終わる。
- アプリの記録（r）も、そのまま `.d1log` に残る。時間を測る項目（`proc_us` など）はシミュでは 0。
- つなぐのは同じ Mac の中（127.0.0.1）だけ。ほかの機械からは受けない。

**シミュで飛んでも、実機で飛べるとは限らない。** 次のものはシミュに入っていない: モーターの振動によるジャイロの偽の回転、
重心のずれ、モーターの個体差、Wi-Fi の遅れと欠落、傾いたまま・勢いよく床に当たったときの動き（高さ0で止まるだけ）。
反トルク・空気抵抗・電池の内部抵抗は見積もり。

通信のしくみ: ソケットは `src/ground_link.jl` が持ち、バイト列の読み書き・操縦の通し番号の判定・設定コマンドの処理は
libfcsim に入ったファームの本物（`comm_wire.c`・`ctrl_seq.c`・`ipc.c`）がする。`c/link.c` がその間をつなぐ。
Wi-Fi と lwIP に触る `comm_core1_pico.c` だけは本物を使えないので、あちらの扱いを変えたら `c/link.c` も合わせる。

## しくみ

```
  機体モデル（vehicle.jl）        simulation.jl                   libfcsim（C）
  ┌──────────────┐  step!(duty)  ┌───────────────────┐  push_imu!  ┌──────────────────────────┐
  │ 力の式・剛体  │◀──────────────│ 物理の1刻み=1/7519秒 │────────────▶│ port_sim.c（IMU・PWM・    │
  │ IMU・電池     │──────────────▶│ 8サンプルごとに      │ run_cycle!  │   時計・電池ADCの偽物）   │
  └──────────────┘  imu!, 電圧   │ ファームの1周期      │◀────────────│ fcsim.c（1周期・コア1の役）│
                                  └───────────────────┘  duty       │ firmware/src/*.c（そのまま）│
                                                                    └──────────────────────────┘
```

- **ファームとの境目**は `docs/hw_boundary.md` のポート4つ（IMU・PWM・時計/WDT・電池ADC）。
  `c/port_sim.c` が同じヘッダを実装し、`firmware/cmake/fc_sources.cmake` の `FC_CORE_SOURCES` をそのままリンクする。
- **1周期**（`c/fcsim.c` の `fcsim_step`）は本物の `control_loop_run_once(c, ev)` を1回呼ぶ（ステップ③b以降）。
  状態機械・見張り役・非常時降下・IMU途絶の判定もファームのものがそのまま動く。
  実機の `control_loop_step` の「INT1を待つ」部分だけをシミュが演じる（8サンプル積んだら INT1 が来た、
  `Scenario` の `int1_ok` が false の周期は来ない＝`run_once(NULL)`）。読み終えてもピンが High なら、すぐもう一度回す。
- **操縦**: `run!` が PC の通信係と同じく 50Hz で操縦パケットを送り、`fcsim_send_packet`（コア1の役）が
  本物のメールボックスに書き、ディスアーム・非常停止の旗も本物の `ipc_flags` に立てる。
  `Controls.arm` は「飛ばしたい」という意思で、アームの手順（飛行指示待機の間、スロットル0でボタンを
  0.1秒押す・離すをくり返す）は `run!` が演じる。`Controls.thrust_g` は `throttle_full_thrust_g`（28g）で割ってスロットルにする。
  `Scenario` の `link_up` が false の間はパケットを送らない（通信途絶の試験）。
- **時間**: 物理の1刻み = IMUの1サンプル（1/7519秒）。8サンプルごとにファームの1周期（約940Hz）。
  デューティは次に変わるまで同じ値を加え続ける。`Simulation(...; pwm_delay_samples = n)` で処理時間ぶん遅らせられる。
- **座標**: 機体モデルは機体の軸（x前・y左・z上）で値を出す。`advance_physics!` が `MOUNT_BODY_TO_BOARD` で
  IMU基板の軸（x右・y前・z上）に直してファームに渡し、ファームが `axis_map {2,-1,3}`（`imu_mount_apply`）で
  機体の軸に戻す。偽IMUの側では並べ替えない（二重になるため）。
- ファームの状態は静的変数1組なので、1プロセスで動かせる機体は1機。強化学習で並列にするときはプロセスを分ける。

## 機体モデルの形（`src/vehicle.jl` の `DroneModel`）

| 関数 | すること |
| --- | --- |
| `reset!(model, rng)` | 初期状態に戻す。ノイズの乱数は `rng` から取る |
| `step!(model, duty, dt, disturbance)` | デューティ（M1..M4、0..1）を `dt` 秒加え続けて1刻み進める。`disturbance` は外乱（世界座標の力 [N]、機体座標のトルク [N·m]） |
| `imu!(model)` | （角速度 [rad/s], 比力 [g]）を機体の軸で返す。比力 = 機体の加速度 − 重力加速度（静止なら上向きに +1g） |
| `battery_voltage(model)` | 端子電圧 [V]（内部抵抗の電圧降下を含む） |
| `truth(model)` | 記録に残す本当の値（`Truth`） |

`Drone` が初代Cの機体、`BenchModel` は物理なしの試験台（姿勢を外から決めるだけ）。
`Drone` の中身は、書き換えない状態 `VehicleState` と、次の状態を返す関数 `step(params, state, duty, dt)`。

## 機体モデル（`src/vehicle.jl`）

1刻みごとに 1→2→3・4 の順に進める。値の出典と「見積もり／仮」の区別は `DroneParams` の各行に書いた。

| 部品 | 式 | 主な値 |
| --- | --- | --- |
| 1. モーター | 定常推力 T = 9.4 × duty × V [g]（HW設計書7章）へ一次遅れ τ=70ms。反トルク = spin × k_q × T[N]、電流 = k_i × T[g] | k_q=0.005m（見積もり 0.003〜0.02）、k_i=0.089A/g（実測4点） |
| 2. 電池 | 端子電圧 = 開放電圧 − 内部抵抗 × 合計電流。モーターは前の刻みの電圧で回す | 内部抵抗は未測定（試験で 0〜0.15Ω を振る） |
| 3. 回転 | I ω̇ = τ − ω × Iω（機体座標）、姿勢はクォータニオンで q ⊗ exp(ωdt/2) | I = (5.7, 6.2, 11.6)×10⁻⁵ kg·m²（部品の実測から計算）、モーターは中心から前後左右 42.43mm（基板外形） |
| 4. 並進と床 | m a = R F + 外乱 − c v + m g。床（z=0）の上では上向きの力が重さを超えるまで動かない。着地は高さ0で止まるだけ | 59.5g（電池込み）、c=0.01 N/(m/s)（見積もり） |
| 5. IMU | 角速度 + バイアス + 雑音、比力 = Rᵀ(a − g)/g₀ + 雑音 | 雑音 0.22dps・6mg（1サンプル）、z バイアス +0.44dps（HW設計書7章） |

傾いたまま着地する・はねる・すべるといった接触は扱わない（MuJoCo版で見る）。

## 最初の4つの試験（`src/scenarios.jl`、`test/flight.jl`）

ファームには高さの制御が無いので、`AltitudePilot`（操縦者の代わり）が本当の高さを見て目標推力を決める。

1. **hover**: アーム → 2.5秒で離陸 → 0.5mでホバリング。
2. **disturbance**: ロール・ピッチ・ヨーに +1mN·m・30ms のパルス、11〜15秒にロールへ一定の 0.2mN·m。
3. **windup**: ロール+5°の床で 8g/モーター待ってから離陸。積分を始めるしきい値 3g（元の仮の値）と 9g（2026-11-13 決定）、姿勢推定の tau_s 0.5s と 2s（同）を比べる。
4. **resistance**: 内部抵抗 0〜0.15Ω で、ホバリング → 6秒で 1.0m へ上昇。電圧の揺れだけを見るため低電圧のしきい値は
   2.9V に下げてある。ファームの既定（3.6V）のままだと 0.05Ω でもホバリング中に非常時降下に入る（設計メモ7章 #7、未決）。
   自作版の床はぶつかったときの衝撃を作らないので、降下の最後の着地の検出は働かず、上限時間（3秒）で止まる（MuJoCo版で見る）。

試験は「いまのファームと仮のゲインでこう振る舞う」という事実を確かめる。わかっている問題は
`@test_broken` にしてあり、直ったら試験が知らせる（`@test` に直す）。

## 状態機械と安全の試験（`test/states.jl`）

通信待機 → 飛行指示待機、アームには 0→1 の変化・スロットル0・バイアスが要る、非常停止の旗はラッチ、
サンプル0個の周期は前回の指令を保ち16周期でIMU途絶、INT1が来ない・読み出し3回連続失敗・INT1の張り付きでIMU途絶、
飛行中の通信途絶で非常時降下（0.5秒後）、傾き60°で非常停止、ディスアームで待機に戻る。

## つなぎ込みの試験（`test/glue.jl`）

つなぎ込みが正しいことだけを見る（物理は見ない）: 刻みがファームと同じ、
静止1秒・水平でアーム、傾けたら推定が追従し戻す向きの指令がミキサーの符号表どおりに配られる、
ディスアームで0、電池電圧がADCを通って届く、機体の軸が基板の軸を往復して戻る（取り付けを間違えると別の軸に出る）、
ミキサーの符号表が設計メモの値、PWMの遅れ、パラメータの検査。

## Python 版との突き合わせ（2027-01-01）

ノイズなしで同じ飛行を回し、全部の周期で比べた（`compare/`）。デューティと状態は完全に一致し、
姿勢と位置の差は倍精度の丸めの大きさだった。乱数の出方が違うので、ノイズありでは1刻みごとには一致しない。

| 飛行 | 周期の数 | 姿勢の差の最大 | 位置の差の最大 | デューティの差 |
| --- | --- | --- | --- | --- |
| hover | 7519 | 6×10⁻¹⁴° | 3×10⁻¹¹ mm | 0 |
| disturbance | 15038 | 2×10⁻¹¹° | 3×10⁻⁸ mm | 0 |
| windup（3g・0.5s） | 9398 | 4×10⁻¹²° | 1×10⁻⁹ mm | 0 |
| windup（9g・2s） | 9398 | 2×10⁻¹²° | 4×10⁻¹⁰ mm | 0 |

8秒のホバリングの計算は、同じ計算機（クラウドの Linux）で Python 版が 6.7 秒、Julia 版が 0.0093 秒（実時間の約860倍）。

```sh
pip install -r sim/requirements.txt
(cd sim && python -m compare.dump_python)       # Python 版の結果を sim/out/compare_*.csv に書く（約1分）
julia --project=sim sim/compare/compare.jl
```

## 操縦アプリとの通信の試験（`test/link.jl`）

アプリの代わりに本物のソケットで操縦・「見ているだけ」・設定 TCP のバイト列を送る: 状態が進んで飛ぶ、ログの中身と
通し番号、こわれたパケットを捨てる、ディスアーム・非常停止、黙ると非常時降下、パラメータの読み書きと拒否、2つ目の接続を断る。
