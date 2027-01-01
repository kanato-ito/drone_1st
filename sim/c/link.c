/**
 * @file link.c
 * @brief 操縦アプリとの通信（fcsim.h の4）。実機の firmware/src/port_pico/comm_core1_pico.c のうち、
 *        Wi-Fi と lwIP に触らない部分と同じことをする。あちらの扱いを変えたら、こちらも合わせること。
 */
#include <stdbool.h>

#include "comm_wire.h"
#include "ctrl_seq.h"
#include "cycle_timer.h"
#include "ipc.h"
#include "mailbox.h"
#include "fcsim.h"

#define LOG_BATCH_TIMEOUT_US 20000u   /* 実機と同じ: 最初の1件からこの時間たったら、8件に満たなくても送る */

void link_reset(void);   /* fcsim.c の fcsim_init から呼ぶ */

static ctrl_seq_t   s_ctrl_seq;
static log_record_t s_batch[COMM_LOG_MAX_RECORDS];
static uint32_t     s_batch_n;
static uint32_t     s_batch_first_us;

void link_reset(void)
{
    ctrl_seq_init(&s_ctrl_seq);
    s_batch_n = 0;
}

int32_t fcsim_udp_receive(const uint8_t *buf, int32_t len)
{
    comm_udp_in_t in;
    if (len < 0 || comm_decode_udp_in(buf, (size_t)len, &in) != COMM_DEC_OK) return 0;
    if (in.kind == COMM_KIND_CONTROL) {
        const uint32_t now_ms = (uint32_t)(fc_clock_now_us64() / 1000u);
        if (ctrl_seq_accepted(ctrl_seq_check(&s_ctrl_seq, in.control.packet_seq, now_ms, NULL))) {
            (void)mailbox_write(&in.control);
        }
        /* 旗は安全側なので、番号の判定で捨てたパケットのものも伝える（実機と同じ） */
        if (in.control.flags & CTRL_FLAG_ESTOP) ipc_flags_request_estop(ipc_flags());
        if (in.control.flags & CTRL_FLAG_DISARM) ipc_flags_request_disarm(ipc_flags());
    }
    return in.kind;
}

int32_t fcsim_udp_log(uint8_t *buf, int32_t cap)
{
    const uint32_t now = fc_clock_now_us32();
    while (s_batch_n < COMM_LOG_MAX_RECORDS && ipc_log_pop(&s_batch[s_batch_n])) {
        if (s_batch_n == 0) s_batch_first_us = now;
        s_batch_n++;
    }
    const bool due = s_batch_n >= COMM_LOG_MAX_RECORDS ||
                     (s_batch_n > 0 && now - s_batch_first_us >= LOG_BATCH_TIMEOUT_US);
    if (!due || cap < 0) return 0;
    const size_t len = comm_encode_log_packet(s_batch, s_batch_n, buf, (size_t)cap);
    s_batch_n = 0;
    return (int32_t)len;
}

int32_t fcsim_tcp_receive(const uint8_t *buf, int32_t avail)
{
    size_t used = 0;
    cmd_msg_t cmd;
    if (avail <= 0) return 0;
    switch (comm_tcp_parse_frame(buf, (size_t)avail, &used, &cmd)) {
    case COMM_TCP_NEED_MORE: return 0;
    case COMM_TCP_BAD:       return -1;
    case COMM_TCP_FRAME:     break;
    }
    return ipc_cmd_push_wait(&cmd, 0) ? (int32_t)used : 0;
}

int32_t fcsim_tcp_reply(uint8_t *buf, int32_t cap)
{
    cmd_reply_t reply;
    if (cap < (int32_t)COMM_TCP_REPLY_FRAME_LEN || !ipc_reply_pop(&reply)) return 0;
    return (int32_t)comm_encode_tcp_reply(&reply, buf, (size_t)cap);
}
