/**
 * @file comm_wire.h
 * @brief ネットワーク上の形式（ワイヤ形式）の変換だけ。純粋C11、SDK非依存（ホストPCで試験する）。
 *
 * 仕様の正本は docs/step4_comm.md（2026-11-30 オーナー承認）。要点:
 *   - リトルエンディアン。構造体をそのまま送らず、項目を1つずつ詰める（すき間なし）。
 *   - UDPは先頭4B = 目印 0x44 0x31（"D1"）・版 1・種類（1=操縦、2=ログ、3=見ているだけ）、末尾にCRC-32。
 *   - CRC-32 は IEEE（zlib.crc32 と同じ。範囲は先頭からCRCの手前まで）。
 *   - 設定TCPは「長さ u16（後ろのバイト数）＋本体」のフレーム。CRC なし。
 * 呼ぶコア: コア1（試験はホスト）。
 */
#ifndef COMM_WIRE_H
#define COMM_WIRE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "control_packet.h"
#include "log_record.h"
#include "cmd_msg.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- ポート（Pico側。Mac側のツールも同じ番号を使う） ---- */
#define COMM_PORT_CONTROL_UDP  47001u  /**< Pico が受ける操縦（種類1・3） */
#define COMM_PORT_LOG_UDP      47002u  /**< Mac が受けるログ（種類2） */
#define COMM_PORT_CONFIG_TCP   47003u  /**< Pico の設定TCPサーバ */

/* ---- UDPの共通 ---- */
#define COMM_MAGIC0   0x44u   /**< 'D' */
#define COMM_MAGIC1   0x31u   /**< '1' */
#define COMM_VERSION  1u

#define COMM_KIND_CONTROL 1u  /**< 操縦（Mac→Pico） */
#define COMM_KIND_LOG     2u  /**< ログ（Pico→Mac） */
#define COMM_KIND_WATCH   3u  /**< 見ているだけ（Mac→Pico） */

#define COMM_HEADER_LEN        4u
#define COMM_CRC_LEN           4u
#define COMM_CONTROL_LEN      32u   /**< 種類1の全長 */
#define COMM_WATCH_LEN        12u   /**< 種類3の全長 */
#define COMM_LOG_HEADER_LEN    8u
#define COMM_LOG_RECORD_LEN  102u   /**< ログ1件のバイト数 */
#define COMM_LOG_MAX_RECORDS   8u
#define COMM_LOG_MAX_LEN     (COMM_LOG_HEADER_LEN + COMM_LOG_RECORD_LEN * COMM_LOG_MAX_RECORDS + COMM_CRC_LEN)  /**< 828 */

/** 受信側が受け取れる最大のUDPパケット長（種類1・3の大きいほう）。 */
#define COMM_UDP_IN_MAX_LEN   COMM_CONTROL_LEN

/** CRC-32（IEEE。反転多項式 0xEDB88320、初期値 0xFFFFFFFF、最後に 0xFFFFFFFF で XOR）。"123456789" → 0xCBF43926。 */
uint32_t comm_crc32(const uint8_t *buf, size_t len);

/** デコード結果。OK 以外は捨てて数える。 */
typedef enum {
    COMM_DEC_OK = 0,
    COMM_DEC_BAD_LEN,      /**< 長さが種類と合わない */
    COMM_DEC_BAD_MAGIC,    /**< 目印が違う */
    COMM_DEC_BAD_VERSION,  /**< 版が違う */
    COMM_DEC_BAD_KIND,     /**< 種類が受け取れないもの */
    COMM_DEC_BAD_CRC,
    COMM_DEC_BAD_VALUE     /**< 操縦の roll/pitch/yaw/throttle が有限でない */
} comm_dec_result_t;

/** Pico が受ける UDP（種類1か3）をデコードした結果。 */
typedef struct {
    uint8_t  kind;             /**< COMM_KIND_CONTROL か COMM_KIND_WATCH。失敗時は、読めたなら種類のバイト、読めなければ 0（種類ごとに数えるため） */
    uint32_t seq;              /**< 種類3の seq（種類1は control.packet_seq と同じ値） */
    control_packet_t control;  /**< 種類1のとき有効 */
} comm_udp_in_t;

/**
 * Pico が受けるUDP（操縦ポート）の1パケットをデコード。種類は1か3だけ受け付ける。
 * 長さ・目印・版・種類・CRC・（種類1の）有限性のどれかが不正なら、対応する値を返す。out->kind は失敗時も書く。
 * 呼ぶコア: コア1。頻度: UDPパケット受信ごと。
 */
comm_dec_result_t comm_decode_udp_in(const uint8_t *buf, size_t len, comm_udp_in_t *out);

/** 操縦パケット（種類1）だけをデコード。種類3などは COMM_DEC_BAD_KIND。 */
comm_dec_result_t comm_decode_control_packet(const uint8_t *buf, size_t len, control_packet_t *out);

/** 操縦パケットを32Bにエンコード（Macの側の動作。試験・ホスト用）。書いたバイト数、cap が足りなければ 0。 */
size_t comm_encode_control_packet(const control_packet_t *pkt, uint8_t *buf, size_t cap);

/** 見ているだけ（種類3、12B）をエンコード。 */
size_t comm_encode_watch_packet(uint32_t seq, uint8_t *buf, size_t cap);

/** ログ1件を102Bに詰める（log_record_t と同じ順）。書いたバイト数、cap が足りなければ 0。 */
size_t comm_encode_log_record(const log_record_t *rec, uint8_t *buf, size_t cap);

/** 102Bからログ1件を読む（試験用）。len が 102 でなければ false。 */
bool comm_decode_log_record(const uint8_t *buf, size_t len, log_record_t *out);

/**
 * ログパケット（種類2）をエンコード。count は 1..COMM_LOG_MAX_RECORDS。書いたバイト数、不正・足りなければ 0。
 * 呼ぶコア: コア1。頻度: 最大8件ごと。
 */
size_t comm_encode_log_packet(const log_record_t *recs, uint32_t count, uint8_t *buf, size_t cap);

/** ログパケットをデコード（試験用）。max 件まで out に入れ、*count に件数。不正なら結果を返す。 */
comm_dec_result_t comm_decode_log_packet(const uint8_t *buf, size_t len, log_record_t *out, uint32_t max, uint32_t *count);

/* ---- 設定TCP ---- */
#define COMM_TCP_MAX_FRAME_BODY 512u  /**< これを超える長さのフレームは不正 */
#define COMM_TCP_REPLY_TYPE     0x80u
#define COMM_TCP_REPLY_BODY_LEN  12u
#define COMM_TCP_REPLY_FRAME_LEN (2u + COMM_TCP_REPLY_BODY_LEN)  /**< 長さ u16 を含めて14B */

/**
 * TCPで受けた設定メッセージの本体（長さ u16 を除いた部分）をコマンドに変換する。不正（長さが種類と合わない・
 * 未知の種類・断片の count が 1..CMD_CHUNK_FLOATS の外）なら false。type の値は cmd_type_t と同じ。
 * 呼ぶコア: コア1。頻度: 設定受信時のみ。
 */
bool comm_decode_tcp_command(const uint8_t *buf, size_t len, cmd_msg_t *out);

/** TCPフレーム解析の結果。 */
typedef enum {
    COMM_TCP_NEED_MORE = 0,  /**< まだ1フレーム分そろっていない */
    COMM_TCP_FRAME,          /**< 1フレーム取り出せた（*consumed バイトを使った） */
    COMM_TCP_BAD             /**< 不正。接続を閉じる */
} comm_tcp_parse_t;

/**
 * 受信バッファの先頭から1フレーム解析する。長さが 0 または 512 超なら、全部そろう前でも BAD。
 * COMM_TCP_FRAME のとき out にコマンド、*consumed に 2+長さ。本体が種類と合わなければ BAD。
 */
comm_tcp_parse_t comm_tcp_parse_frame(const uint8_t *buf, size_t avail, size_t *consumed, cmd_msg_t *out);

/** 返信を長さ u16 つきの14Bに詰める。書いたバイト数、cap が足りなければ 0。 */
size_t comm_encode_tcp_reply(const cmd_reply_t *r, uint8_t *buf, size_t cap);

#ifdef __cplusplus
}
#endif

#endif /* COMM_WIRE_H */
