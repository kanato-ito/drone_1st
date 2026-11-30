/**
 * @file comm_wire.c
 * @brief ワイヤ形式の変換（comm_wire.h）。純粋C11。構造体をそのまま送らず、項目を1つずつリトルエンディアンで詰める。
 */
#include <math.h>
#include <string.h>
#include "comm_wire.h"

/* ---------------------------------------------------------------- 詰める・読む道具 */

static void put_u8(uint8_t *b, size_t *o, uint8_t v) { b[(*o)++] = v; }
static void put_u16(uint8_t *b, size_t *o, uint16_t v)
{
    b[(*o)++] = (uint8_t)(v & 0xFFu);
    b[(*o)++] = (uint8_t)(v >> 8);
}
static void put_u32(uint8_t *b, size_t *o, uint32_t v)
{
    for (int i = 0; i < 4; i++) b[(*o)++] = (uint8_t)((v >> (8 * i)) & 0xFFu);
}
static void put_f32(uint8_t *b, size_t *o, float f)
{
    uint32_t v;
    memcpy(&v, &f, sizeof(v));
    put_u32(b, o, v);
}

static uint16_t get_u16(const uint8_t *b, size_t *o)
{
    uint16_t v = (uint16_t)(b[*o] | (b[*o + 1] << 8));
    *o += 2;
    return v;
}
static uint32_t get_u32(const uint8_t *b, size_t *o)
{
    uint32_t v = (uint32_t)b[*o] | ((uint32_t)b[*o + 1] << 8) | ((uint32_t)b[*o + 2] << 16) | ((uint32_t)b[*o + 3] << 24);
    *o += 4;
    return v;
}
static float get_f32(const uint8_t *b, size_t *o)
{
    uint32_t v = get_u32(b, o);
    float f;
    memcpy(&f, &v, sizeof(f));
    return f;
}

/* ---------------------------------------------------------------- CRC-32 */

uint32_t comm_crc32(const uint8_t *buf, size_t len)
{
    /* 4ビットずつ引く小さな表（反転多項式 0xEDB88320）。1バイトを2回に分けて処理する */
    static const uint32_t tbl[16] = {
        0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu, 0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
        0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu, 0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu,
    };
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= buf[i];
        crc = (crc >> 4) ^ tbl[crc & 0x0Fu];
        crc = (crc >> 4) ^ tbl[crc & 0x0Fu];
    }
    return crc ^ 0xFFFFFFFFu;
}

/* ---------------------------------------------------------------- UDP */

static void put_header(uint8_t *b, size_t *o, uint8_t kind)
{
    put_u8(b, o, COMM_MAGIC0);
    put_u8(b, o, COMM_MAGIC1);
    put_u8(b, o, (uint8_t)COMM_VERSION);
    put_u8(b, o, kind);
}

/** 末尾にCRC（先頭からCRCの手前まで）を付ける。 */
static void put_crc(uint8_t *b, size_t *o)
{
    uint32_t crc = comm_crc32(b, *o);
    put_u32(b, o, crc);
}

comm_dec_result_t comm_decode_udp_in(const uint8_t *buf, size_t len, comm_udp_in_t *out)
{
    memset(out, 0, sizeof(*out));
    if (len < COMM_HEADER_LEN) return COMM_DEC_BAD_LEN;
    out->kind = buf[3];   /* 失敗でも種類ごとに数えられるよう、先に入れる */
    if (buf[0] != COMM_MAGIC0 || buf[1] != COMM_MAGIC1) return COMM_DEC_BAD_MAGIC;
    if (buf[2] != COMM_VERSION) return COMM_DEC_BAD_VERSION;

    size_t expect;
    if (buf[3] == COMM_KIND_CONTROL) expect = COMM_CONTROL_LEN;
    else if (buf[3] == COMM_KIND_WATCH) expect = COMM_WATCH_LEN;
    else return COMM_DEC_BAD_KIND;
    if (len != expect) return COMM_DEC_BAD_LEN;

    size_t o = expect - COMM_CRC_LEN;
    const uint32_t want = comm_crc32(buf, o);
    if (get_u32(buf, &o) != want) return COMM_DEC_BAD_CRC;

    o = COMM_HEADER_LEN;
    if (buf[3] == COMM_KIND_WATCH) {
        out->seq = get_u32(buf, &o);
        return COMM_DEC_OK;
    }
    control_packet_t *c = &out->control;
    c->packet_seq = get_u32(buf, &o);
    c->roll = get_f32(buf, &o);
    c->pitch = get_f32(buf, &o);
    c->yaw = get_f32(buf, &o);
    c->throttle = get_f32(buf, &o);
    c->flags = get_u32(buf, &o);
    out->seq = c->packet_seq;
    if (!(isfinite(c->roll) && isfinite(c->pitch) && isfinite(c->yaw) && isfinite(c->throttle))) {
        memset(c, 0, sizeof(*c));   /* 不正なら中身は渡さない */
        return COMM_DEC_BAD_VALUE;
    }
    return COMM_DEC_OK;
}

comm_dec_result_t comm_decode_control_packet(const uint8_t *buf, size_t len, control_packet_t *out)
{
    comm_udp_in_t in;
    comm_dec_result_t r = comm_decode_udp_in(buf, len, &in);
    if (r != COMM_DEC_OK) return r;
    if (in.kind != COMM_KIND_CONTROL) return COMM_DEC_BAD_KIND;
    *out = in.control;
    return COMM_DEC_OK;
}

size_t comm_encode_control_packet(const control_packet_t *pkt, uint8_t *buf, size_t cap)
{
    if (cap < COMM_CONTROL_LEN) return 0;
    size_t o = 0;
    put_header(buf, &o, (uint8_t)COMM_KIND_CONTROL);
    put_u32(buf, &o, pkt->packet_seq);
    put_f32(buf, &o, pkt->roll);
    put_f32(buf, &o, pkt->pitch);
    put_f32(buf, &o, pkt->yaw);
    put_f32(buf, &o, pkt->throttle);
    put_u32(buf, &o, pkt->flags);
    put_crc(buf, &o);
    return o;
}

size_t comm_encode_watch_packet(uint32_t seq, uint8_t *buf, size_t cap)
{
    if (cap < COMM_WATCH_LEN) return 0;
    size_t o = 0;
    put_header(buf, &o, (uint8_t)COMM_KIND_WATCH);
    put_u32(buf, &o, seq);
    put_crc(buf, &o);
    return o;
}

/* ---------------------------------------------------------------- ログ */

size_t comm_encode_log_record(const log_record_t *r, uint8_t *buf, size_t cap)
{
    if (cap < COMM_LOG_RECORD_LEN) return 0;
    size_t o = 0;
    put_u32(buf, &o, r->seq);
    put_u32(buf, &o, r->cycle_start_us);
    put_u32(buf, &o, r->dropped_total);
    put_u16(buf, &o, r->wake_latency_us);
    put_u16(buf, &o, r->proc_us);
    put_u16(buf, &o, r->policy_us);
    put_u16(buf, &o, r->battery_mv);
    put_u16(buf, &o, r->int1_missed);
    put_u8(buf, &o, r->fifo_words);
    put_u8(buf, &o, r->state);
    put_u8(buf, &o, r->estop_reason);
    put_u8(buf, &o, r->descent_reason);
    put_u8(buf, &o, r->active_controller);
    put_u8(buf, &o, r->takeover_reason);
    put_u8(buf, &o, r->flags);
    put_u8(buf, &o, r->reserved);
    for (int i = 0; i < 3; i++) put_f32(buf, &o, r->attitude[i]);
    for (int i = 0; i < 3; i++) put_f32(buf, &o, r->rate[i]);
    for (int i = 0; i < 3; i++) put_f32(buf, &o, r->target_att[i]);
    put_f32(buf, &o, r->target_thrust);
    for (int i = 0; i < 4; i++) put_f32(buf, &o, r->output[i]);
    for (int i = 0; i < 4; i++) put_f32(buf, &o, r->duty[i]);
    return o;   /* COMM_LOG_RECORD_LEN */
}

bool comm_decode_log_record(const uint8_t *buf, size_t len, log_record_t *r)
{
    if (len != COMM_LOG_RECORD_LEN) return false;
    size_t o = 0;
    r->seq = get_u32(buf, &o);
    r->cycle_start_us = get_u32(buf, &o);
    r->dropped_total = get_u32(buf, &o);
    r->wake_latency_us = get_u16(buf, &o);
    r->proc_us = get_u16(buf, &o);
    r->policy_us = get_u16(buf, &o);
    r->battery_mv = get_u16(buf, &o);
    r->int1_missed = get_u16(buf, &o);
    r->fifo_words = buf[o++];
    r->state = buf[o++];
    r->estop_reason = buf[o++];
    r->descent_reason = buf[o++];
    r->active_controller = buf[o++];
    r->takeover_reason = buf[o++];
    r->flags = buf[o++];
    r->reserved = buf[o++];
    for (int i = 0; i < 3; i++) r->attitude[i] = get_f32(buf, &o);
    for (int i = 0; i < 3; i++) r->rate[i] = get_f32(buf, &o);
    for (int i = 0; i < 3; i++) r->target_att[i] = get_f32(buf, &o);
    r->target_thrust = get_f32(buf, &o);
    for (int i = 0; i < 4; i++) r->output[i] = get_f32(buf, &o);
    for (int i = 0; i < 4; i++) r->duty[i] = get_f32(buf, &o);
    return true;
}

size_t comm_encode_log_packet(const log_record_t *recs, uint32_t count, uint8_t *buf, size_t cap)
{
    if (count < 1u || count > COMM_LOG_MAX_RECORDS) return 0;
    const size_t total = COMM_LOG_HEADER_LEN + (size_t)count * COMM_LOG_RECORD_LEN + COMM_CRC_LEN;
    if (cap < total) return 0;
    size_t o = 0;
    put_header(buf, &o, (uint8_t)COMM_KIND_LOG);
    put_u8(buf, &o, (uint8_t)count);
    put_u8(buf, &o, 0); put_u8(buf, &o, 0); put_u8(buf, &o, 0);   /* 予備 */
    for (uint32_t i = 0; i < count; i++) {
        (void)comm_encode_log_record(&recs[i], buf + o, cap - o);
        o += COMM_LOG_RECORD_LEN;
    }
    put_crc(buf, &o);
    return o;
}

comm_dec_result_t comm_decode_log_packet(const uint8_t *buf, size_t len, log_record_t *out, uint32_t max, uint32_t *count)
{
    *count = 0;
    if (len < COMM_LOG_HEADER_LEN + COMM_CRC_LEN) return COMM_DEC_BAD_LEN;
    if (buf[0] != COMM_MAGIC0 || buf[1] != COMM_MAGIC1) return COMM_DEC_BAD_MAGIC;
    if (buf[2] != COMM_VERSION) return COMM_DEC_BAD_VERSION;
    if (buf[3] != COMM_KIND_LOG) return COMM_DEC_BAD_KIND;
    const uint32_t n = buf[4];
    if (n < 1u || n > COMM_LOG_MAX_RECORDS) return COMM_DEC_BAD_LEN;
    if (len != COMM_LOG_HEADER_LEN + (size_t)n * COMM_LOG_RECORD_LEN + COMM_CRC_LEN) return COMM_DEC_BAD_LEN;
    size_t o = len - COMM_CRC_LEN;
    const uint32_t want = comm_crc32(buf, o);
    if (get_u32(buf, &o) != want) return COMM_DEC_BAD_CRC;
    for (uint32_t i = 0; i < n && i < max; i++) {
        (void)comm_decode_log_record(buf + COMM_LOG_HEADER_LEN + (size_t)i * COMM_LOG_RECORD_LEN, COMM_LOG_RECORD_LEN, &out[i]);
        *count = i + 1u;
    }
    return COMM_DEC_OK;
}

/* ---------------------------------------------------------------- 設定TCP */

bool comm_decode_tcp_command(const uint8_t *buf, size_t len, cmd_msg_t *out)
{
    memset(out, 0, sizeof(*out));
    if (len < 1u) return false;
    size_t o;
    switch (buf[0]) {
    case CMD_SET_PARAM:          /* type, 予備, param_id u16, request_id u32, value f32 */
        if (len != 12u) return false;
        out->type = CMD_SET_PARAM;
        o = 2;
        out->param_id = get_u16(buf, &o);
        out->request_id = get_u32(buf, &o);
        out->u.value = get_f32(buf, &o);
        return true;
    case CMD_SELECT_CONTROLLER:  /* type, 予備×3, request_id u32, controller_id u32 */
        if (len != 12u) return false;
        out->type = CMD_SELECT_CONTROLLER;
        o = 4;
        out->request_id = get_u32(buf, &o);
        out->u.controller_id = get_u32(buf, &o);
        return true;
    case CMD_POLICY_CHUNK: {     /* type, 予備, count u16, request_id u32, offset_floats u32, data f32×count */
        if (len < 12u) return false;
        o = 2;
        const uint32_t count = get_u16(buf, &o);
        if (count < 1u || count > CMD_CHUNK_FLOATS) return false;
        if (len != 12u + 4u * (size_t)count) return false;
        out->type = CMD_POLICY_CHUNK;
        out->request_id = get_u32(buf, &o);
        out->u.chunk.offset_floats = get_u32(buf, &o);
        out->u.chunk.count = count;
        for (uint32_t i = 0; i < count; i++) out->u.chunk.data[i] = get_f32(buf, &o);
        return true;
    }
    case CMD_POLICY_COMMIT:      /* type, 予備×3, request_id u32, crc32 u32, activation u32 */
        if (len != 16u) return false;
        out->type = CMD_POLICY_COMMIT;
        o = 4;
        out->request_id = get_u32(buf, &o);
        out->u.commit.crc32 = get_u32(buf, &o);
        out->u.commit.activation = get_u32(buf, &o);
        return true;
    case CMD_GET_PARAM:          /* type, 予備, param_id u16, request_id u32 */
        if (len != 8u) return false;
        out->type = CMD_GET_PARAM;
        o = 2;
        out->param_id = get_u16(buf, &o);
        out->request_id = get_u32(buf, &o);
        return true;
    default:
        return false;
    }
}

comm_tcp_parse_t comm_tcp_parse_frame(const uint8_t *buf, size_t avail, size_t *consumed, cmd_msg_t *out)
{
    *consumed = 0;
    if (avail < 2u) return COMM_TCP_NEED_MORE;
    size_t o = 0;
    const size_t body = get_u16(buf, &o);
    if (body == 0u || body > COMM_TCP_MAX_FRAME_BODY) return COMM_TCP_BAD;   /* 全部そろうのを待たずに閉じる */
    if (avail >= 3u && (buf[2] < CMD_SET_PARAM || buf[2] > CMD_GET_PARAM)) return COMM_TCP_BAD;   /* 未知の種類も早めに */
    if (avail < 2u + body) return COMM_TCP_NEED_MORE;
    if (!comm_decode_tcp_command(buf + 2, body, out)) return COMM_TCP_BAD;
    *consumed = 2u + body;
    return COMM_TCP_FRAME;
}

size_t comm_encode_tcp_reply(const cmd_reply_t *r, uint8_t *buf, size_t cap)
{
    if (cap < COMM_TCP_REPLY_FRAME_LEN) return 0;
    size_t o = 0;
    put_u16(buf, &o, (uint16_t)COMM_TCP_REPLY_BODY_LEN);
    put_u8(buf, &o, (uint8_t)COMM_TCP_REPLY_TYPE);
    put_u8(buf, &o, r->result);
    put_u16(buf, &o, r->param_id);
    put_u32(buf, &o, r->request_id);
    put_f32(buf, &o, r->value);
    return o;
}
