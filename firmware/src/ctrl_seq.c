/**
 * @file ctrl_seq.c
 * @brief 操縦パケットの通し番号の判定（提案）。決まりは ctrl_seq.h。
 */
#include "ctrl_seq.h"

#include <stddef.h>

void ctrl_seq_init(ctrl_seq_t *s)
{
    s->seen = false;
    s->last_seq = 0u;
    s->last_ms = 0u;
}

static ctrl_seq_result_t accept(ctrl_seq_t *s, uint32_t seq, uint32_t now_ms, ctrl_seq_result_t r)
{
    s->seen = true;
    s->last_seq = seq;
    s->last_ms = now_ms;
    return r;
}

ctrl_seq_result_t ctrl_seq_check(ctrl_seq_t *s, uint32_t seq, uint32_t now_ms, uint32_t *skipped)
{
    if (skipped != NULL) *skipped = 0u;
    if (!s->seen) return accept(s, seq, now_ms, CTRL_SEQ_NEW);

    const uint32_t d = seq - s->last_seq;   /* 32bit の巻き戻りも差で扱う */
    if (d != 0u && d < 0x80000000u) {
        if (skipped != NULL) *skipped = d - 1u;
        return accept(s, seq, now_ms, CTRL_SEQ_NEW);
    }

    /* 同じか古い番号 */
    const uint32_t back = 0u - d;            /* 戻った量（同じなら 0） */
    const bool long_quiet = (uint32_t)(now_ms - s->last_ms) >= CTRL_SEQ_RESYNC_MS;
    if (back > CTRL_SEQ_OLD_RANGE || long_quiet) {
        return accept(s, seq, now_ms, CTRL_SEQ_RESTART);
    }
    return (back == 0u) ? CTRL_SEQ_DUP : CTRL_SEQ_OLD;
}
