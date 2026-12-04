/**
 * @file ctrl_seq.h
 * @brief 操縦パケットの通し番号（packet_seq）の判定。純粋C11、SDK非依存（ホストPCで試験する）。
 *
 * 提案（メモに無い）: 同じ番号が2回届く・古い番号が後から届くことがあるので、
 * 新しい番号の操縦パケットだけをメールボックスに書く。実機の10分の確認で、同じパケットが
 * 8〜9秒に1回、2回届いていた（Mac は1回しか送っていないことを tcpdump で確かめた。docs/step4_comm.md）。
 *
 * 判定:
 *   - 最初の1個・前より新しい番号 → NEW（受け入れる。*skipped に飛んだ数）
 *   - 前と同じ番号 → DUP（捨てる）
 *   - CTRL_SEQ_OLD_RANGE 以内で古い番号 → OLD（捨てる。順番の入れ替わり）
 *   - それより大きく戻った番号、または最後に受け入れてから CTRL_SEQ_RESYNC_MS 以上たったときの古い・同じ番号
 *     → RESTART（受け入れる。送り側が起動し直したとみなし、基準を取り直す）
 * 32bit の巻き戻り（0xFFFFFFFF → 0）は差で扱うので、新しい番号として受け入れる。
 * 呼ぶコア: コア1（試験はホスト）。
 */
#ifndef CTRL_SEQ_H
#define CTRL_SEQ_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CTRL_SEQ_OLD_RANGE  100u   /**< 提案（仮）: これ以内で戻ったら「順番の入れ替わり」。50Hz で2秒分 */
#define CTRL_SEQ_RESYNC_MS  250u   /**< 提案（仮）: 最後に受け入れてからこれ以上たったら、古い番号でも起動し直しとみなす（comm_timeout 500ms の半分） */

typedef enum {
    CTRL_SEQ_NEW = 0,   /**< 受け入れる */
    CTRL_SEQ_RESTART,   /**< 受け入れる（基準を取り直した） */
    CTRL_SEQ_DUP,       /**< 捨てる（同じ番号） */
    CTRL_SEQ_OLD        /**< 捨てる（少し古い番号） */
} ctrl_seq_result_t;

typedef struct {
    bool     seen;      /**< 一度でも受け入れたか */
    uint32_t last_seq;  /**< 最後に受け入れた番号 */
    uint32_t last_ms;   /**< 最後に受け入れた時刻 [ms]（巻き戻りは差で扱う） */
} ctrl_seq_t;

/** 状態を空にする（まだ何も受け入れていない）。 */
void ctrl_seq_init(ctrl_seq_t *s);

/**
 * 番号 seq のパケットを時刻 now_ms に受け取ったときの判定。受け入れたとき（NEW/RESTART）だけ状態を進める。
 * skipped が NULL でなければ、NEW のとき飛んだ数（seq - 前の番号 - 1）、それ以外は 0 を書く。
 */
ctrl_seq_result_t ctrl_seq_check(ctrl_seq_t *s, uint32_t seq, uint32_t now_ms, uint32_t *skipped);

/** 受け入れる判定か（NEW か RESTART）。 */
static inline bool ctrl_seq_accepted(ctrl_seq_result_t r)
{
    return r == CTRL_SEQ_NEW || r == CTRL_SEQ_RESTART;
}

#ifdef __cplusplus
}
#endif

#endif /* CTRL_SEQ_H */
