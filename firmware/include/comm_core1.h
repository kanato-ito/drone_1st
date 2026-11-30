/**
 * @file comm_core1.h
 * @brief コア1の入口。Wi-Fi（UDP操縦・ログ、TCP設定）とUSB表示。
 *
 * Wi-FiとUSBの初期化は必ずコア1で行う（その割り込みをコア1に届けるため、設計メモ3章）。
 * コア0から multicore_launch_core1(comm_core1_entry) で起動する。
 * ワイヤ形式の変換（エンコード・デコード・CRC・TCPフレーム）は SDK 非依存の comm_wire.h にある。
 * 仕様は docs/step4_comm.md。実装は src/port_pico/comm_core1_pico.c（SDK・lwIP に触る）。
 * SDK非依存に保つため、cyw43/lwIP/tinyusb の型はこのヘッダに出さない。
 */
#ifndef COMM_CORE1_H
#define COMM_CORE1_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * コア1の入口。USB・Wi-Fi を初期化し、以後
 *   UDP受信→mailbox_write（と非常停止・ディスアームの旗）、ipc_log_pop→UDP送信、
 *   TCP受信→コマンドキュー、返信キュー→TCP、1秒に1回のUSB表示
 * を繰り返す。戻らない。
 * 呼ぶコア: コア1（起動）。頻度: 起動時に1回。ipc_init() の後に起動すること。
 * 通信途絶の判定はここではしない（コア0の仕事。コア1が止まっても止められるように）。
 */
void comm_core1_entry(void);

#ifdef __cplusplus
}
#endif

#endif /* COMM_CORE1_H */
