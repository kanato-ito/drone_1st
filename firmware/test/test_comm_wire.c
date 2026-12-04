/**
 * @file test_comm_wire.c
 * @brief ワイヤ形式（comm_wire）と、パラメータのID指定の読み書き（params_get_by_id / params_set_by_id）の試験。
 *
 * 固定ベクトルは Python の zlib.crc32 と struct で作った（tools/comm_check.py selftest も同じ値を使う）。
 */
#include <stdlib.h>
#include "comm_wire.h"
#include "ctrl_seq.h"
#include "params.h"
#include "test_common.h"

/* ---- 道具 ---- */

static size_t from_hex(const char *hex, uint8_t *out)
{
    size_t n = 0;
    for (; hex[0] && hex[1]; hex += 2) {
        char t[3] = { hex[0], hex[1], 0 };
        out[n++] = (uint8_t)strtoul(t, NULL, 16);
    }
    return n;
}

/* 固定ベクトル（Python で作成） */
#define VEC_CONTROL "44310101443322110000803f000000c00000003f0000803e05000000a92e0de7"
#define VEC_WATCH   "443101030d0c0b0a81054cb2"
#define VEC_LOG_REC \
    "0403020108070605090000000a000b000c00740e0d000e03000001001100cdcccc3dcdcc4c3e9a99993ecdcccc3e0000003f9a99193f3333333fcdcc4c3f6666663f0000803fcdcc8c3f9a99993f6666a63f3333b33f0000c03fcdcccc3f9a99d93f6666e63f"
#define VEC_LOG_PKT \
    "44310102010000000403020108070605090000000a000b000c00740e0d000e03000001001100cdcccc3dcdcc4c3e9a99993ecdcccc3e0000003f9a99193f3333333fcdcc4c3f6666663f0000803fcdcc8c3f9a99993f6666a63f3333b33f0000c03fcdcccc3f9a99d93f6666e63fc236a688"

/** 末尾のCRCを付け直す（不正な中身でCRCだけ正しいパケットを作る）。 */
static void fix_crc(uint8_t *b, size_t len)
{
    uint32_t c = comm_crc32(b, len - 4);
    for (int i = 0; i < 4; i++) b[len - 4 + (size_t)i] = (uint8_t)(c >> (8 * i));
}

/* ---- CRC ---- */

static void test_wire_crc(void)
{
    CHECK(comm_crc32((const uint8_t *)"123456789", 9) == 0xCBF43926u);   /* 既知値（IEEE） */
    CHECK(comm_crc32((const uint8_t *)"", 0) == 0x00000000u);
    CHECK(comm_crc32((const uint8_t *)"a", 1) == 0xE8B7BE43u);
}

/* ---- 操縦（種類1） ---- */

static void test_wire_control(void)
{
    uint8_t exp[64], buf[64];
    size_t n = from_hex(VEC_CONTROL, exp);
    CHECK(n == COMM_CONTROL_LEN);

    control_packet_t p = { .roll = 1.0f, .pitch = -2.0f, .yaw = 0.5f, .throttle = 0.25f, .flags = 5u, .packet_seq = 0x11223344u };
    CHECK(comm_encode_control_packet(&p, buf, sizeof(buf)) == 32);
    CHECK(memcmp(buf, exp, 32) == 0);                       /* 固定ベクトルと一致 */
    CHECK(comm_encode_control_packet(&p, buf, 31) == 0);    /* 足りなければ0 */

    control_packet_t d;
    CHECK(comm_decode_control_packet(exp, 32, &d) == COMM_DEC_OK);
    CHECK(d.packet_seq == 0x11223344u && d.roll == 1.0f && d.pitch == -2.0f && d.yaw == 0.5f &&
          d.throttle == 0.25f && d.flags == (CTRL_FLAG_ARM_REQ | CTRL_FLAG_ESTOP));

    comm_udp_in_t in;
    CHECK(comm_decode_udp_in(exp, 32, &in) == COMM_DEC_OK && in.kind == COMM_KIND_CONTROL && in.seq == 0x11223344u);

    /* 往復（いくつかの値） */
    const float vals[] = { 0.0f, -0.0f, 1e-30f, 3.14159f, -1000.5f, 3.0e38f };
    for (size_t i = 0; i < sizeof(vals) / sizeof(vals[0]); i++) {
        control_packet_t a = { vals[i], -vals[i], vals[i] * 0.5f, vals[i] + 1.0f, 0xFFFFFFFFu, (uint32_t)i * 977u };
        control_packet_t b;
        size_t m = comm_encode_control_packet(&a, buf, sizeof(buf));
        CHECK(m == 32 && comm_decode_control_packet(buf, m, &b) == COMM_DEC_OK);
        CHECK(memcmp(&a, &b, sizeof(a)) == 0);
    }
}

static void test_wire_control_reject(void)
{
    uint8_t good[32], b[64];
    from_hex(VEC_CONTROL, good);
    comm_udp_in_t in;

    /* 長さ */
    CHECK(comm_decode_udp_in(good, 31, &in) == COMM_DEC_BAD_LEN && in.kind == COMM_KIND_CONTROL);
    memcpy(b, good, 32); b[32] = 0;
    CHECK(comm_decode_udp_in(b, 33, &in) == COMM_DEC_BAD_LEN);
    CHECK(comm_decode_udp_in(good, 3, &in) == COMM_DEC_BAD_LEN && in.kind == 0);
    CHECK(comm_decode_udp_in(good, 0, &in) == COMM_DEC_BAD_LEN);
    /* 目印 */
    memcpy(b, good, 32); b[0] = 0x45; fix_crc(b, 32);
    CHECK(comm_decode_udp_in(b, 32, &in) == COMM_DEC_BAD_MAGIC);
    memcpy(b, good, 32); b[1] = 0x32; fix_crc(b, 32);
    CHECK(comm_decode_udp_in(b, 32, &in) == COMM_DEC_BAD_MAGIC);
    /* 版 */
    memcpy(b, good, 32); b[2] = 2; fix_crc(b, 32);
    CHECK(comm_decode_udp_in(b, 32, &in) == COMM_DEC_BAD_VERSION);
    /* 種類: 2（ログ）・0・4 は受け付けない。種類3で長さ32も不正 */
    for (uint8_t k = 0; k < 8; k++) {
        if (k == 1 || k == 3) continue;
        memcpy(b, good, 32); b[3] = k; fix_crc(b, 32);
        CHECK(comm_decode_udp_in(b, 32, &in) == COMM_DEC_BAD_KIND && in.kind == k);
    }
    memcpy(b, good, 32); b[3] = 3; fix_crc(b, 32);
    CHECK(comm_decode_udp_in(b, 32, &in) == COMM_DEC_BAD_LEN && in.kind == 3);
    /* CRC: どの1ビットが変わっても拒否（全ビット） */
    for (size_t i = 0; i < 32; i++) {
        for (int bit = 0; bit < 8; bit++) {
            memcpy(b, good, 32); b[i] ^= (uint8_t)(1u << bit);
            CHECK(comm_decode_udp_in(b, 32, &in) != COMM_DEC_OK);
        }
    }
    memcpy(b, good, 32); b[31] ^= 1;
    CHECK(comm_decode_udp_in(b, 32, &in) == COMM_DEC_BAD_CRC);
    /* 非有限（NaN・±inf）は CRC が正しくても拒否。どの項目でも */
    const uint32_t bad_bits[] = { 0x7FC00000u, 0x7F800000u, 0xFF800000u };
    for (size_t field = 0; field < 4; field++) {
        for (size_t k = 0; k < 3; k++) {
            memcpy(b, good, 32);
            for (int i = 0; i < 4; i++) b[8 + field * 4 + (size_t)i] = (uint8_t)(bad_bits[k] >> (8 * i));
            fix_crc(b, 32);
            control_packet_t d;
            CHECK(comm_decode_control_packet(b, 32, &d) == COMM_DEC_BAD_VALUE);
            CHECK(comm_decode_udp_in(b, 32, &in) == COMM_DEC_BAD_VALUE && in.kind == COMM_KIND_CONTROL);
        }
    }
}

/* ---- 見ているだけ（種類3） ---- */

static void test_wire_watch(void)
{
    uint8_t exp[32], buf[32];
    CHECK(from_hex(VEC_WATCH, exp) == COMM_WATCH_LEN);
    CHECK(comm_encode_watch_packet(0x0A0B0C0Du, buf, sizeof(buf)) == 12 && memcmp(buf, exp, 12) == 0);
    CHECK(comm_encode_watch_packet(1u, buf, 11) == 0);
    comm_udp_in_t in;
    CHECK(comm_decode_udp_in(exp, 12, &in) == COMM_DEC_OK && in.kind == COMM_KIND_WATCH && in.seq == 0x0A0B0C0Du);
    /* 操縦用の関数は種類3を受け付けない */
    control_packet_t d;
    CHECK(comm_decode_control_packet(exp, 12, &d) == COMM_DEC_BAD_KIND);
    /* 不正 */
    CHECK(comm_decode_udp_in(exp, 11, &in) == COMM_DEC_BAD_LEN && in.kind == COMM_KIND_WATCH);
    exp[8] ^= 0x10;
    CHECK(comm_decode_udp_in(exp, 12, &in) == COMM_DEC_BAD_CRC && in.kind == COMM_KIND_WATCH);
    from_hex(VEC_WATCH, exp);
    exp[2] = 0; fix_crc(exp, 12);
    CHECK(comm_decode_udp_in(exp, 12, &in) == COMM_DEC_BAD_VERSION);
}

/* ---- ログ（種類2） ---- */

static log_record_t make_rec(uint32_t i)
{
    log_record_t r;
    memset(&r, 0, sizeof(r));
    r.seq = i; r.cycle_start_us = 1000u * i; r.dropped_total = i / 3u;
    r.wake_latency_us = 11; r.proc_us = (uint16_t)(300 + i); r.policy_us = 7; r.battery_mv = 3900; r.int1_missed = 1;
    r.fifo_words = 16; r.state = 4; r.estop_reason = 2; r.descent_reason = 1; r.active_controller = 1;
    r.takeover_reason = 3; r.flags = 0x15; r.reserved = 0;
    for (int k = 0; k < 3; k++) { r.attitude[k] = 0.01f * (float)(k + 1); r.rate[k] = -0.5f * (float)k; r.target_att[k] = 0.25f * (float)k; }
    r.target_thrust = 12.5f;
    for (int k = 0; k < 4; k++) { r.output[k] = (float)k + 0.5f; r.duty[k] = 0.1f * (float)k; }
    return r;
}

static void test_wire_log(void)
{
    uint8_t rec_b[128], exp[256], buf[COMM_LOG_MAX_LEN + 16];
    /* 固定ベクトル: 1件パケット（8 + 102 + 4 = 114B） */
    CHECK(from_hex(VEC_LOG_REC, rec_b) == COMM_LOG_RECORD_LEN);
    size_t n = from_hex(VEC_LOG_PKT, exp);
    CHECK(n == 114);
    log_record_t r;
    CHECK(comm_decode_log_record(rec_b, COMM_LOG_RECORD_LEN, &r));
    CHECK(r.seq == 0x01020304u && r.cycle_start_us == 0x05060708u && r.dropped_total == 9u);
    CHECK(r.wake_latency_us == 10 && r.proc_us == 11 && r.policy_us == 12 && r.battery_mv == 3700 && r.int1_missed == 13);
    CHECK(r.fifo_words == 14 && r.state == 3 && r.estop_reason == 0 && r.descent_reason == 0 &&
          r.active_controller == 1 && r.takeover_reason == 0 && r.flags == 0x11 && r.reserved == 0);
    CHECK(r.attitude[0] == 0.1f && r.attitude[1] == 0.2f && r.duty[3] == (float)(0.1 * 18));
    size_t m = comm_encode_log_packet(&r, 1, buf, sizeof(buf));
    CHECK(m == 114 && memcmp(buf, exp, 114) == 0);
    CHECK(comm_encode_log_record(&r, buf, sizeof(buf)) == COMM_LOG_RECORD_LEN && memcmp(buf, rec_b, COMM_LOG_RECORD_LEN) == 0);

    /* 1〜8件の往復。8件で828B */
    for (uint32_t cnt = 1; cnt <= COMM_LOG_MAX_RECORDS; cnt++) {
        log_record_t in_r[8], out_r[8];
        for (uint32_t i = 0; i < cnt; i++) in_r[i] = make_rec(100 + i);
        size_t len = comm_encode_log_packet(in_r, cnt, buf, sizeof(buf));
        CHECK(len == 8 + 102 * cnt + 4);
        if (cnt == 8) CHECK(len == 828 && len == COMM_LOG_MAX_LEN);
        CHECK(buf[4] == cnt && buf[5] == 0 && buf[6] == 0 && buf[7] == 0);
        uint32_t got = 0;
        CHECK(comm_decode_log_packet(buf, len, out_r, 8, &got) == COMM_DEC_OK && got == cnt);
        for (uint32_t i = 0; i < cnt; i++) {
            uint8_t a[COMM_LOG_RECORD_LEN], b[COMM_LOG_RECORD_LEN];   /* 構造体にはパディングがあるので、詰めたバイト列で比べる */
            CHECK(comm_encode_log_record(&in_r[i], a, sizeof(a)) == COMM_LOG_RECORD_LEN);
            CHECK(comm_encode_log_record(&out_r[i], b, sizeof(b)) == COMM_LOG_RECORD_LEN);
            CHECK(memcmp(a, b, sizeof(a)) == 0);
            CHECK(in_r[i].seq == out_r[i].seq && in_r[i].duty[3] == out_r[i].duty[3] && in_r[i].flags == out_r[i].flags);
        }
    }
    /* 件数0・9・足りない出力は0 */
    log_record_t nine[9];
    for (int i = 0; i < 9; i++) nine[i] = make_rec((uint32_t)i);
    CHECK(comm_encode_log_packet(nine, 0, buf, sizeof(buf)) == 0);
    CHECK(comm_encode_log_packet(nine, 9, buf, sizeof(buf)) == 0);
    CHECK(comm_encode_log_packet(nine, 8, buf, 827) == 0);
    CHECK(comm_encode_log_packet(nine, 8, buf, 828) == 828);
    CHECK(comm_encode_log_record(nine, buf, 101) == 0);

    /* 受信側（試験用デコード）の不正拒否 */
    log_record_t out_r[8]; uint32_t got;
    size_t len = comm_encode_log_packet(nine, 2, buf, sizeof(buf));
    CHECK(comm_decode_log_packet(buf, len - 1, out_r, 8, &got) == COMM_DEC_BAD_LEN);
    buf[len - 1] ^= 1;
    CHECK(comm_decode_log_packet(buf, len, out_r, 8, &got) == COMM_DEC_BAD_CRC);
    buf[len - 1] ^= 1;
    buf[4] = 3; fix_crc(buf, len);
    CHECK(comm_decode_log_packet(buf, len, out_r, 8, &got) == COMM_DEC_BAD_LEN);   /* 件数と長さが合わない */
}

/* ---- 設定TCP ---- */

static void test_wire_tcp_commands(void)
{
    uint8_t b[600];
    cmd_msg_t m;

    /* SET_PARAM 12B: type=1, 予備, param_id=20, request_id=0x01020304, value=1.5 */
    size_t n = from_hex("0100" "1400" "04030201" "0000c03f", b);
    CHECK(n == 12 && comm_decode_tcp_command(b, n, &m));
    CHECK(m.type == CMD_SET_PARAM && m.param_id == 20 && m.request_id == 0x01020304u && m.u.value == 1.5f);
    CHECK(!comm_decode_tcp_command(b, 11, &m));
    CHECK(!comm_decode_tcp_command(b, 13, &m));

    /* SELECT_CONTROLLER 12B */
    n = from_hex("02000000" "05000000" "01000000", b);
    CHECK(comm_decode_tcp_command(b, n, &m) && m.type == CMD_SELECT_CONTROLLER && m.request_id == 5 && m.u.controller_id == 1);
    CHECK(!comm_decode_tcp_command(b, 11, &m));

    /* POLICY_COMMIT 16B */
    n = from_hex("04000000" "09000000" "78563412" "01000000", b);
    CHECK(n == 16 && comm_decode_tcp_command(b, n, &m));
    CHECK(m.type == CMD_POLICY_COMMIT && m.request_id == 9 && m.u.commit.crc32 == 0x12345678u && m.u.commit.activation == 1);
    CHECK(!comm_decode_tcp_command(b, 12, &m));

    /* GET_PARAM 8B */
    n = from_hex("0500" "6600" "07000000", b);
    CHECK(n == 8 && comm_decode_tcp_command(b, n, &m));
    CHECK(m.type == CMD_GET_PARAM && m.param_id == 102 && m.request_id == 7);
    CHECK(!comm_decode_tcp_command(b, 7, &m));
    CHECK(!comm_decode_tcp_command(b, 9, &m));

    /* POLICY_CHUNK 12+4×count: count=2 */
    n = from_hex("0300" "0200" "0a000000" "10000000" "0000803f" "000000c0", b);
    CHECK(n == 20 && comm_decode_tcp_command(b, n, &m));
    CHECK(m.type == CMD_POLICY_CHUNK && m.request_id == 10 && m.u.chunk.offset_floats == 16 && m.u.chunk.count == 2 &&
          m.u.chunk.data[0] == 1.0f && m.u.chunk.data[1] == -2.0f);
    CHECK(!comm_decode_tcp_command(b, 19, &m));   /* 長さが count と合わない */
    CHECK(!comm_decode_tcp_command(b, 24, &m));
    /* count=0, count=CMD_CHUNK_FLOATS+1 は不正。CMD_CHUNK_FLOATS ちょうどは可 */
    memset(b, 0, sizeof(b));
    b[0] = 3; b[2] = 0;
    CHECK(!comm_decode_tcp_command(b, 12, &m));
    b[2] = (uint8_t)CMD_CHUNK_FLOATS; b[3] = 0;
    CHECK(comm_decode_tcp_command(b, 12 + 4 * CMD_CHUNK_FLOATS, &m) && m.u.chunk.count == CMD_CHUNK_FLOATS);
    b[2] = (uint8_t)(CMD_CHUNK_FLOATS + 1);
    CHECK(!comm_decode_tcp_command(b, 12 + 4 * (CMD_CHUNK_FLOATS + 1), &m));

    /* 未知の type・空 */
    b[0] = 0; CHECK(!comm_decode_tcp_command(b, 12, &m));
    b[0] = 6; CHECK(!comm_decode_tcp_command(b, 12, &m));
    b[0] = 0x80; CHECK(!comm_decode_tcp_command(b, 12, &m));
    CHECK(!comm_decode_tcp_command(b, 0, &m));
}

static void test_wire_tcp_frames(void)
{
    uint8_t b[700];
    cmd_msg_t m;
    size_t used;

    /* 1フレーム（SET_PARAM）＋続きの一部 */
    size_t n = from_hex("0c00" "0100" "1400" "04030201" "0000c03f" "0800" "05", b);
    CHECK(comm_tcp_parse_frame(b, n, &used, &m) == COMM_TCP_FRAME && used == 14 && m.type == CMD_SET_PARAM);
    /* 続き: 2番目はまだ途中 */
    CHECK(comm_tcp_parse_frame(b + 14, n - 14, &used, &m) == COMM_TCP_NEED_MORE && used == 0);
    /* 途中までのどこでも NEED_MORE（不正にならない） */
    for (size_t k = 0; k < 14; k++) CHECK(comm_tcp_parse_frame(b, k, &used, &m) == COMM_TCP_NEED_MORE);
    /* 2フレーム連続 */
    n = from_hex("0800" "0500" "6600" "07000000" "0800" "0500" "0100" "08000000", b);
    CHECK(comm_tcp_parse_frame(b, n, &used, &m) == COMM_TCP_FRAME && used == 10 && m.param_id == 102);
    CHECK(comm_tcp_parse_frame(b + used, n - used, &used, &m) == COMM_TCP_FRAME && used == 10 && m.param_id == 1 && m.request_id == 8);

    /* 不正: 長さ0・512超（本体がそろう前でも）・種類と長さが合わない・未知の種類 */
    n = from_hex("0000", b);
    CHECK(comm_tcp_parse_frame(b, n, &used, &m) == COMM_TCP_BAD);
    n = from_hex("0102", b);   /* 長さ 513 */
    CHECK(comm_tcp_parse_frame(b, n, &used, &m) == COMM_TCP_BAD);
    n = from_hex("0002", b);   /* 長さ 512: ここでは不正でない（本体待ち）*/
    CHECK(comm_tcp_parse_frame(b, n, &used, &m) == COMM_TCP_NEED_MORE);
    memset(b, 0, sizeof(b)); b[0] = 0x00; b[1] = 0x02; b[2] = 3; b[4] = 48;   /* 512B本体だが POLICY_CHUNK の長さと合わない */
    CHECK(comm_tcp_parse_frame(b, 514, &used, &m) == COMM_TCP_BAD);
    n = from_hex("0800" "0100" "1400" "04030201", b);   /* SET_PARAM に8Bの本体 */
    CHECK(comm_tcp_parse_frame(b, n, &used, &m) == COMM_TCP_BAD);
    n = from_hex("0c00" "09000000" "00000000" "00000000", b);   /* 未知の type は、全部そろう前に不正 */
    CHECK(comm_tcp_parse_frame(b, 3, &used, &m) == COMM_TCP_BAD);
    CHECK(comm_tcp_parse_frame(b, n, &used, &m) == COMM_TCP_BAD);
    n = from_hex("0c00" "00000000" "00000000" "00000000", b);   /* type 0 */
    CHECK(comm_tcp_parse_frame(b, n, &used, &m) == COMM_TCP_BAD);

    /* 最大の POLICY_CHUNK（12+4×48 = 204B）は通る */
    memset(b, 0, sizeof(b));
    b[0] = (uint8_t)(12 + 4 * CMD_CHUNK_FLOATS); b[1] = 0; b[2] = 3; b[4] = (uint8_t)CMD_CHUNK_FLOATS;
    CHECK(comm_tcp_parse_frame(b, 2 + 12 + 4 * CMD_CHUNK_FLOATS, &used, &m) == COMM_TCP_FRAME && used == 2u + 12u + 4u * CMD_CHUNK_FLOATS);
}

static void test_wire_tcp_reply(void)
{
    uint8_t b[32], exp[32];
    cmd_reply_t r;
    memset(&r, 0, sizeof(r));
    r.request_id = 5; r.result = CMD_RESULT_ACCEPTED; r.param_id = 20; r.value = 2.5f;
    CHECK(from_hex("0c00" "80" "00" "1400" "05000000" "00002040", exp) == 14);
    CHECK(comm_encode_tcp_reply(&r, b, sizeof(b)) == 14 && memcmp(b, exp, 14) == 0);
    CHECK(comm_encode_tcp_reply(&r, b, 13) == 0);
    r.result = CMD_RESULT_REJECTED_STATE; r.param_id = 0; r.value = 0.0f; r.request_id = 0xFFFFFFFFu;
    CHECK(comm_encode_tcp_reply(&r, b, sizeof(b)) == 14);
    CHECK(b[0] == 12 && b[1] == 0 && b[2] == 0x80 && b[3] == 1 && b[4] == 0 && b[5] == 0 &&
          b[6] == 0xFF && b[9] == 0xFF && b[10] == 0 && b[13] == 0);
}

/* ---- GET_PARAM / SET_PARAM（ID指定の読み書き） ---- */

static void test_params_by_id_roundtrip(void)
{
    params_t p;
    params_set_defaults(&p);
    CHECK(params_validate(&p));

    /* 全IDを走査: 取れるIDの数と、同じ値を set して通ること（全IDが読み書きできる） */
    int count = 0;
    for (uint32_t id = 0; id < 400; id++) {
        float v;
        if (!params_get_by_id(&p, (uint16_t)id, &v)) {
            CHECK(!params_set_by_id(&p, (uint16_t)id, 1.0f));   /* 未知IDは set も拒否 */
            continue;
        }
        count++;
        params_t q = p;
        CHECK(params_set_by_id(&q, (uint16_t)id, v));
        float w = -1.0f;
        CHECK(params_get_by_id(&q, (uint16_t)id, &w) && w == v);
        CHECK(memcmp(&p, &q, sizeof(p)) == 0);   /* 同じ値なら全体が変わらない（隣の項目を壊さない） */
    }
    CHECK(count == 18 + 18 + 1 + 7 + 4 + 8 + 4 + 7 + 6 + 1 + 1);   /* PID36 + i_enable + 姿勢7 + 機体4 + 傾き・安全系8 + guard4 + 電池7 + 降下6 + gyro1 + log1 */
    CHECK(count == 75);

    /* 既存のID値は変えない */
    CHECK(PARAM_ID_PID_ANGLE_KP_ROLL == 1 && PARAM_ID_PID_RATE_KP_ROLL == 20 && PARAM_ID_TILT_TAKEOVER_RAD == 100 &&
          PARAM_ID_TILT_ESTOP_RAD == 101 && PARAM_ID_COMM_TIMEOUT_MS == 102 && PARAM_ID_BATT_V_LOW == 120);

    /* 未知ID・NaN・inf */
    float v = 7.0f;
    CHECK(!params_get_by_id(&p, 0, &v) && v == 7.0f);   /* 失敗のとき out は変えない */
    CHECK(!params_get_by_id(&p, 19, &v) && !params_get_by_id(&p, 39, &v) && !params_get_by_id(&p, 65535, &v));
    CHECK(!params_set_by_id(&p, 1, NAN) && !params_set_by_id(&p, 1, INFINITY) && !params_set_by_id(&p, 1, -INFINITY));
}

static void test_params_by_id_values(void)
{
    params_t p;
    params_set_defaults(&p);
    float v;

    /* PIDのIDの割り当て（軸×項目）。set したIDだけが変わる */
    CHECK(params_set_by_id(&p, 1, 5.0f) && p.pid.angle[0].kp == 5.0f);
    CHECK(params_set_by_id(&p, 2, 0.5f) && p.pid.angle[0].ki == 0.5f);
    CHECK(params_set_by_id(&p, 3, 0.1f) && p.pid.angle[0].kd == 0.1f);
    CHECK(params_set_by_id(&p, 4, 0.5f) && p.pid.angle[0].i_limit == 0.5f);
    CHECK(params_set_by_id(&p, 5, 3.5f) && p.pid.angle[0].out_limit == 3.5f);
    CHECK(params_set_by_id(&p, 6, 20.0f) && p.pid.angle[0].d_lpf_hz == 20.0f);
    CHECK(params_set_by_id(&p, 7, 4.5f) && p.pid.angle[1].kp == 4.5f);
    CHECK(params_set_by_id(&p, 13, 2.5f) && p.pid.angle[2].kp == 2.5f);
    CHECK(params_set_by_id(&p, 18, 10.0f) && p.pid.angle[2].d_lpf_hz == 10.0f);
    CHECK(params_set_by_id(&p, 20, 0.9f) && p.pid.rate[0].kp == 0.9f);
    CHECK(params_set_by_id(&p, 27, 0.7f) && p.pid.rate[1].ki == 0.7f);
    CHECK(params_set_by_id(&p, 31, 30.0f) && p.pid.rate[1].d_lpf_hz == 30.0f);
    CHECK(params_set_by_id(&p, 32, 0.6f) && p.pid.rate[2].kp == 0.6f);
    CHECK(params_set_by_id(&p, 37, 40.0f) && p.pid.rate[2].d_lpf_hz == 40.0f);
    CHECK(params_set_by_id(&p, 38, 8.0f) && p.pid.i_enable_thrust_g == 8.0f);
    CHECK(params_validate(&p));

    /* 範囲外は拒否して元のまま */
    params_t before = p;
    CHECK(!params_set_by_id(&p, 1, -1.0f));                       /* 負のゲイン */
    CHECK(!params_set_by_id(&p, 4, 100.0f));                      /* I項の上限が出力の上限を超える */
    CHECK(!params_set_by_id(&p, PARAM_ID_TILT_TAKEOVER_RAD, 2.0f));   /* 取り上げが非常停止以上 */
    CHECK(!params_set_by_id(&p, PARAM_ID_TILT_ESTOP_RAD, 4.0f));  /* π超 */
    CHECK(!params_set_by_id(&p, PARAM_ID_AF_DUTY_MAX, 1.5f) && !params_set_by_id(&p, PARAM_ID_AF_DUTY_MAX, 0.0f));
    CHECK(!params_set_by_id(&p, PARAM_ID_BATT_V_LOW, 5.0f));      /* v_max 超 */
    CHECK(!params_set_by_id(&p, PARAM_ID_BATT_ADC_VREF_V, 0.0f));
    CHECK(!params_set_by_id(&p, PARAM_ID_ATT_TAU_S, 0.0f));
    CHECK(!params_set_by_id(&p, PARAM_ID_GYRO_FILTER_CUTOFF_HZ, 2000.0f));
    CHECK(!params_set_by_id(&p, PARAM_ID_SAFETY_WDT_TIMEOUT_MS, 10.0f));   /* 20ms 未満 */
    CHECK(!params_set_by_id(&p, PARAM_ID_COMM_TIMEOUT_MS, 0.0f));
    CHECK(!params_set_by_id(&p, PARAM_ID_GUARD_POLICY_SAT_CYCLES, 0.0f));
    CHECK(memcmp(&p, &before, sizeof(p)) == 0);

    /* 整数の項目: 整数のみ。小数・負・大きすぎは拒否 */
    CHECK(params_set_by_id(&p, PARAM_ID_COMM_TIMEOUT_MS, 800.0f) && p.safety.comm_timeout_ms == 800);
    CHECK(params_get_by_id(&p, PARAM_ID_COMM_TIMEOUT_MS, &v) && v == 800.0f);
    CHECK(!params_set_by_id(&p, PARAM_ID_COMM_TIMEOUT_MS, 800.5f));
    CHECK(!params_set_by_id(&p, PARAM_ID_COMM_TIMEOUT_MS, -3.0f));
    CHECK(!params_set_by_id(&p, PARAM_ID_COMM_TIMEOUT_MS, 4294967296.0f));
    CHECK(p.safety.comm_timeout_ms == 800);
    CHECK(params_set_by_id(&p, PARAM_ID_GUARD_POLICY_SAT_CYCLES, 65535.0f) && p.guard.policy_sat_cycles == 65535);
    CHECK(!params_set_by_id(&p, PARAM_ID_GUARD_POLICY_SAT_CYCLES, 65536.0f));
    CHECK(!params_set_by_id(&p, PARAM_ID_GUARD_POLICY_SAT_CYCLES, 1.5f));
    CHECK(p.guard.policy_sat_cycles == 65535);
    CHECK(params_set_by_id(&p, PARAM_ID_ATT_STILL_HOLD_MS, 2000.0f) && p.attitude.still_hold_ms == 2000);
    CHECK(!params_set_by_id(&p, PARAM_ID_ATT_STILL_HOLD_MS, 0.1f));

    /* log_every_n: 1..100 */
    CHECK(params_get_by_id(&p, PARAM_ID_LOG_EVERY_N, &v) && v == 1.0f);
    CHECK(params_set_by_id(&p, PARAM_ID_LOG_EVERY_N, 100.0f) && p.comm.log_every_n == 100);
    CHECK(params_set_by_id(&p, PARAM_ID_LOG_EVERY_N, 1.0f) && p.comm.log_every_n == 1);
    CHECK(!params_set_by_id(&p, PARAM_ID_LOG_EVERY_N, 0.0f));
    CHECK(!params_set_by_id(&p, PARAM_ID_LOG_EVERY_N, 101.0f));
    CHECK(!params_set_by_id(&p, PARAM_ID_LOG_EVERY_N, 2.5f));
    CHECK(!params_set_by_id(&p, PARAM_ID_LOG_EVERY_N, -1.0f));
    CHECK(p.comm.log_every_n == 1);
    p.comm.log_every_n = 0;
    CHECK(!params_validate(&p));
    p.comm.log_every_n = 101;
    CHECK(!params_validate(&p));
}

/* ---------------------------------------------------------------- 操縦パケットの番号の判定（ctrl_seq、提案） */

static void test_ctrl_seq_basic(void)
{
    ctrl_seq_t s;
    uint32_t sk = 99u;
    ctrl_seq_init(&s);
    /* 最初の1個は何番でも受け入れる */
    CHECK(ctrl_seq_check(&s, 10u, 1000u, &sk) == CTRL_SEQ_NEW && sk == 0u);
    /* 次の番号 */
    CHECK(ctrl_seq_check(&s, 11u, 1020u, &sk) == CTRL_SEQ_NEW && sk == 0u);
    /* 同じ番号は捨てる。状態は進めない */
    CHECK(ctrl_seq_check(&s, 11u, 1021u, &sk) == CTRL_SEQ_DUP && sk == 0u);
    CHECK(s.last_seq == 11u && s.last_ms == 1020u);
    /* 飛び: 12,13 が来ずに 14 */
    CHECK(ctrl_seq_check(&s, 14u, 1080u, &sk) == CTRL_SEQ_NEW && sk == 2u);
    /* 遅れて届いた 13 は古いので捨てる */
    CHECK(ctrl_seq_check(&s, 13u, 1085u, &sk) == CTRL_SEQ_OLD && sk == 0u);
    CHECK(s.last_seq == 14u);
    CHECK(ctrl_seq_check(&s, 15u, 1100u, NULL) == CTRL_SEQ_NEW);   /* skipped は NULL でもよい */
    CHECK(ctrl_seq_accepted(CTRL_SEQ_NEW) && ctrl_seq_accepted(CTRL_SEQ_RESTART));
    CHECK(!ctrl_seq_accepted(CTRL_SEQ_DUP) && !ctrl_seq_accepted(CTRL_SEQ_OLD));
}

static void test_ctrl_seq_restart(void)
{
    ctrl_seq_t s;
    uint32_t sk = 99u;
    ctrl_seq_init(&s);
    CHECK(ctrl_seq_check(&s, 5000u, 0u, &sk) == CTRL_SEQ_NEW);
    /* ちょうど OLD_RANGE だけ戻る: 入れ替わりとみなして捨てる */
    CHECK(ctrl_seq_check(&s, 5000u - CTRL_SEQ_OLD_RANGE, 10u, &sk) == CTRL_SEQ_OLD);
    /* それより大きく戻る: 送り側の起動し直し。受け入れて基準を取り直す */
    CHECK(ctrl_seq_check(&s, 5000u - CTRL_SEQ_OLD_RANGE - 1u, 20u, &sk) == CTRL_SEQ_RESTART && sk == 0u);
    CHECK(s.last_seq == 5000u - CTRL_SEQ_OLD_RANGE - 1u && s.last_ms == 20u);
    /* 1 から送り直し（大きく戻る） */
    CHECK(ctrl_seq_check(&s, 1u, 40u, &sk) == CTRL_SEQ_RESTART);
    CHECK(ctrl_seq_check(&s, 2u, 60u, &sk) == CTRL_SEQ_NEW && sk == 0u);

    /* 短い送信のあとすぐ起動し直した（番号が少ししか戻らない）: 静かな時間が RESYNC_MS 未満なら捨て、以上なら受け入れる */
    ctrl_seq_init(&s);
    CHECK(ctrl_seq_check(&s, 30u, 1000u, &sk) == CTRL_SEQ_NEW);
    CHECK(ctrl_seq_check(&s, 1u, 1000u + CTRL_SEQ_RESYNC_MS - 1u, &sk) == CTRL_SEQ_OLD);
    CHECK(ctrl_seq_check(&s, 1u, 1000u + CTRL_SEQ_RESYNC_MS, &sk) == CTRL_SEQ_RESTART);
    CHECK(ctrl_seq_check(&s, 2u, 1000u + CTRL_SEQ_RESYNC_MS + 20u, &sk) == CTRL_SEQ_NEW);
    /* 同じ番号でも、長く静かだったあとなら受け入れる（中身は同じなので害はない） */
    CHECK(ctrl_seq_check(&s, 2u, 1000u + 2u * CTRL_SEQ_RESYNC_MS + 20u, &sk) == CTRL_SEQ_RESTART);
}

static void test_ctrl_seq_wrap(void)
{
    ctrl_seq_t s;
    uint32_t sk = 99u;
    ctrl_seq_init(&s);
    /* 番号の巻き戻り（0xFFFFFFFF → 0）は新しい番号 */
    CHECK(ctrl_seq_check(&s, 0xFFFFFFFEu, 0u, &sk) == CTRL_SEQ_NEW);
    CHECK(ctrl_seq_check(&s, 0xFFFFFFFFu, 20u, &sk) == CTRL_SEQ_NEW && sk == 0u);
    CHECK(ctrl_seq_check(&s, 1u, 40u, &sk) == CTRL_SEQ_NEW && sk == 1u);     /* 0 が飛んだ */
    CHECK(ctrl_seq_check(&s, 0xFFFFFFFFu, 45u, &sk) == CTRL_SEQ_OLD);        /* 巻き戻りをまたいだ古い番号 */
    /* 時刻 [ms] の巻き戻りも差で扱う */
    ctrl_seq_init(&s);
    CHECK(ctrl_seq_check(&s, 7u, 0xFFFFFFF0u, &sk) == CTRL_SEQ_NEW);
    CHECK(ctrl_seq_check(&s, 7u, 0x00000010u, &sk) == CTRL_SEQ_DUP);         /* 0x20 ms しかたっていない */
}

const test_t g_tests_comm[] = {
    { "comm: CRC-32（既知値 123456789 → 0xCBF43926）", test_wire_crc },
    { "comm: 操縦パケット 固定ベクトル・往復", test_wire_control },
    { "comm: 操縦パケット 長さ・目印・版・種類・CRC・非有限の拒否", test_wire_control_reject },
    { "comm: 見ているだけ（種類3）", test_wire_watch },
    { "comm: ログパケット 固定ベクトル・1〜8件の往復・不正", test_wire_log },
    { "comm: TCPコマンド 5種類の解釈と不正長の拒否", test_wire_tcp_commands },
    { "comm: TCPフレーム（連続・途中・512超・種類と長さの不一致）", test_wire_tcp_frames },
    { "comm: TCP返信のエンコード", test_wire_tcp_reply },
    { "params: 全IDの読み書き往復（get→set で同じ値）", test_params_by_id_roundtrip },
    { "params: IDの割り当て・範囲外と整数でない値の拒否・log_every_n", test_params_by_id_values },
    { "ctrl_seq: 新しい番号・同じ番号・飛び・古い番号", test_ctrl_seq_basic },
    { "ctrl_seq: 送り側の起動し直し（大きく戻る・長く静か）", test_ctrl_seq_restart },
    { "ctrl_seq: 番号と時刻の32bit巻き戻り", test_ctrl_seq_wrap },
};
const int g_tests_comm_n = (int)(sizeof(g_tests_comm) / sizeof(g_tests_comm[0]));
