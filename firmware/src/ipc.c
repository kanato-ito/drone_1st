/**
 * @file ipc.c
 * @brief コア間の受け渡しのうち、キュー3本（ログ・コマンド・返信）の実体と入口（ipc.h）。純粋C11。
 *
 * 満杯のときの方針はここで決める（spsc_ring は false を返すだけ）:
 *   ログ(0→1)   ... 新しいほうを捨てて、捨てた数を数える（待たない）
 *   コマンド(1→0) ... 空くまで待つ。ただし timeout_us で諦める
 *   返信(0→1)   ... 捨てる
 * 旗の実体と ipc_flags() は ipc_flags.c にある（旗とキューを別々に試験できるように）。
 */
#include "ipc.h"
#include "cycle_timer.h"   /* fc_clock_now_us64（ポート。ipc_cmd_push_wait の時間切れ判定） */

static log_record_t s_log_buf[IPC_LOG_QUEUE_CAPACITY];
static cmd_msg_t    s_cmd_buf[IPC_CMD_QUEUE_CAPACITY];
static cmd_reply_t  s_reply_buf[IPC_REPLY_QUEUE_CAPACITY];

static spsc_ring_t s_log_ring;
static spsc_ring_t s_cmd_ring;
static spsc_ring_t s_reply_ring;

/* ログの通し番号と捨てた数は、書くのはコア0だけ。試験や監視でコア1から読めるよう atomic にしておく */
static _Atomic uint32_t s_log_seq;
static _Atomic uint32_t s_log_dropped;

void ipc_init(void)
{
    ipc_flags_init(ipc_flags());
    (void)spsc_ring_init(&s_log_ring, s_log_buf, (uint32_t)sizeof(s_log_buf[0]), IPC_LOG_QUEUE_CAPACITY);
    (void)spsc_ring_init(&s_cmd_ring, s_cmd_buf, (uint32_t)sizeof(s_cmd_buf[0]), IPC_CMD_QUEUE_CAPACITY);
    (void)spsc_ring_init(&s_reply_ring, s_reply_buf, (uint32_t)sizeof(s_reply_buf[0]), IPC_REPLY_QUEUE_CAPACITY);
    atomic_store_explicit(&s_log_seq, 0u, memory_order_relaxed);
    atomic_store_explicit(&s_log_dropped, 0u, memory_order_relaxed);
}

bool ipc_log_push(log_record_t *rec)
{
    /* 通し番号は積めても捨てても進める。PC側は seq の飛びで欠落を知る */
    const uint32_t seq = atomic_load_explicit(&s_log_seq, memory_order_relaxed);
    atomic_store_explicit(&s_log_seq, seq + 1u, memory_order_relaxed);
    const uint32_t dropped = atomic_load_explicit(&s_log_dropped, memory_order_relaxed);
    rec->seq = seq;
    rec->dropped_total = dropped;   /* このレコードより前に捨てた数 */
    if (spsc_ring_push(&s_log_ring, rec)) return true;
    atomic_store_explicit(&s_log_dropped, dropped + 1u, memory_order_relaxed);   /* 次のレコードから見える */
    return false;
}

bool ipc_log_pop(log_record_t *rec) { return spsc_ring_pop(&s_log_ring, rec); }

bool ipc_cmd_push_wait(const cmd_msg_t *cmd, uint32_t timeout_us)
{
    if (spsc_ring_push(&s_cmd_ring, cmd)) return true;
    if (timeout_us == 0u) return false;   /* 1回だけ試す */
    /* コア1は timeout_us を小さく（0など）してネットワーク処理を回しながら再試行する（architecture.md #8）。
     * 長く待つと、非常停止を含むUDP受信まで止まる */
    const uint64_t start = fc_clock_now_us64();
    while ((fc_clock_now_us64() - start) < (uint64_t)timeout_us) {
        if (spsc_ring_push(&s_cmd_ring, cmd)) return true;
    }
    return spsc_ring_push(&s_cmd_ring, cmd);   /* 時間切れの境目に空いた分を取りこぼさない */
}

bool ipc_cmd_pop(cmd_msg_t *cmd) { return spsc_ring_pop(&s_cmd_ring, cmd); }

bool ipc_reply_push(const cmd_reply_t *r) { return spsc_ring_push(&s_reply_ring, r); }   /* 満杯なら捨てる */

bool ipc_reply_pop(cmd_reply_t *r) { return spsc_ring_pop(&s_reply_ring, r); }

uint32_t ipc_log_dropped_total(void) { return atomic_load_explicit(&s_log_dropped, memory_order_relaxed); }

uint32_t ipc_log_next_seq(void) { return atomic_load_explicit(&s_log_seq, memory_order_relaxed); }
