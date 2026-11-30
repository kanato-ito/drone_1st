/**
 * @file spsc_ring.c
 * @brief 書く側1つ・読む側1つのロックなしリングバッファ（spsc_ring.h）。純粋C11（<stdatomic.h>）。
 *
 * head は書く側だけ、tail は読む側だけが書く（1つの変数に書くコアは1つ）。
 * どちらも単調増加の通し番号で、添字は & (capacity-1)。uint32_t が一周しても
 * 「head - tail」の引き算（符号なし）は正しい件数になるので、満杯判定は head - tail == capacity。
 *
 * メモリ順序:
 *   push ... tail を acquire で読む → 空きを確認 → 要素を memcpy → head を release で書く
 *   pop  ... head を acquire で読む → 要素を memcpy → tail を release で書く
 * release で書いた head を相手が acquire で読めば、その前に書いた要素の中身も見える。
 * tail の release/acquire は、読み終えた枠を書く側が上書きしてよい、という合図。
 */
#include <string.h>
#include "spsc_ring.h"

bool spsc_ring_init(spsc_ring_t *r, void *storage, uint32_t elem_size, uint32_t capacity)
{
    if (r == NULL || storage == NULL || elem_size == 0u) return false;
    if (capacity == 0u || (capacity & (capacity - 1u)) != 0u) return false;   /* 2のべき乗だけ */
    r->buf = (uint8_t *)storage;
    r->elem_size = elem_size;
    r->capacity = capacity;
    atomic_store_explicit(&r->head, 0u, memory_order_relaxed);
    atomic_store_explicit(&r->tail, 0u, memory_order_relaxed);
    return true;
}

bool spsc_ring_push(spsc_ring_t *r, const void *elem)
{
    if (r->buf == NULL || r->capacity == 0u) return false;   /* 未初期化は何もしない */
    const uint32_t head = atomic_load_explicit(&r->head, memory_order_relaxed);   /* 自分だけが書く */
    const uint32_t tail = atomic_load_explicit(&r->tail, memory_order_acquire);
    if ((uint32_t)(head - tail) >= r->capacity) return false;                     /* 満杯 */
    memcpy(r->buf + (size_t)(head & (r->capacity - 1u)) * r->elem_size, elem, r->elem_size);
    atomic_store_explicit(&r->head, head + 1u, memory_order_release);
    return true;
}

bool spsc_ring_pop(spsc_ring_t *r, void *elem)
{
    if (r->buf == NULL || r->capacity == 0u) return false;
    const uint32_t tail = atomic_load_explicit(&r->tail, memory_order_relaxed);   /* 自分だけが書く */
    const uint32_t head = atomic_load_explicit(&r->head, memory_order_acquire);
    if (head == tail) return false;                                               /* 空 */
    memcpy(elem, r->buf + (size_t)(tail & (r->capacity - 1u)) * r->elem_size, r->elem_size);
    atomic_store_explicit(&r->tail, tail + 1u, memory_order_release);
    return true;
}

uint32_t spsc_ring_count(const spsc_ring_t *r)
{
    /* tail を先に読む: 後から読む head は tail 以上なので、引き算が負（巨大値）にならない */
    const uint32_t tail = atomic_load_explicit(&r->tail, memory_order_acquire);
    const uint32_t head = atomic_load_explicit(&r->head, memory_order_acquire);
    return (uint32_t)(head - tail);
}
