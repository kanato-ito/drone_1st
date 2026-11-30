/**
 * @file test_ring.c
 * @brief spsc_ring と ipc（ログ・コマンド・返信のキュー）の本物の試験。コア1の役は試験が演じる。
 *        2スレッドのストレス試験は pthread を使う（Makefile の -pthread）。
 */
#include <pthread.h>
#include <sched.h>
#include "spsc_ring.h"
#include "ipc.h"
#include "fake_port.h"
#include "test_common.h"

typedef struct { uint32_t idx; uint32_t inv; uint32_t pad[2]; } item_t;

static item_t mk(uint32_t i) { item_t e = { i, ~i, { i * 3u, i * 7u } }; return e; }
static bool item_ok(const item_t *e, uint32_t i)
{
    return e->idx == i && e->inv == ~i && e->pad[0] == i * 3u && e->pad[1] == i * 7u;
}

static void test_ring_init_failures(void)
{
    spsc_ring_t r;
    item_t buf[8];
    CHECK(spsc_ring_init(&r, buf, sizeof(item_t), 8));
    CHECK(!spsc_ring_init(&r, buf, sizeof(item_t), 0));      /* 容量0 */
    CHECK(!spsc_ring_init(&r, buf, sizeof(item_t), 3));      /* 2のべき乗でない */
    CHECK(!spsc_ring_init(&r, buf, sizeof(item_t), 12));
    CHECK(!spsc_ring_init(&r, NULL, sizeof(item_t), 8));     /* 領域なし */
    CHECK(!spsc_ring_init(&r, buf, 0, 8));                   /* 要素の大きさ0 */
    CHECK(spsc_ring_init(&r, buf, sizeof(item_t), 1));       /* 1も2のべき乗 */
    CHECK(spsc_ring_init(&r, buf, sizeof(item_t), 2));

    /* 初期化していないリングは何もせず false（落ちない） */
    spsc_ring_t z;
    memset(&z, 0, sizeof(z));
    item_t e = mk(1);
    CHECK(!spsc_ring_push(&z, &e));
    CHECK(!spsc_ring_pop(&z, &e));
}

static void test_ring_basic(void)
{
    spsc_ring_t r;
    item_t buf[8];
    CHECK(spsc_ring_init(&r, buf, sizeof(item_t), 8));
    item_t e;
    CHECK(spsc_ring_count(&r) == 0);
    CHECK(!spsc_ring_pop(&r, &e));                           /* 空 */
    for (uint32_t i = 0; i < 8; i++) { item_t v = mk(i); CHECK(spsc_ring_push(&r, &v)); CHECK(spsc_ring_count(&r) == i + 1); }
    { item_t v = mk(99); CHECK(!spsc_ring_push(&r, &v)); }   /* 満杯: 書かない */
    CHECK(spsc_ring_count(&r) == 8);
    for (uint32_t i = 0; i < 8; i++) { CHECK(spsc_ring_pop(&r, &e)); CHECK(item_ok(&e, i)); }   /* FIFO順 */
    CHECK(!spsc_ring_pop(&r, &e));
    CHECK(spsc_ring_count(&r) == 0);

    /* 満杯で拒否された要素は入っていない。1つ空けると入る */
    for (uint32_t i = 0; i < 8; i++) { item_t v = mk(i); spsc_ring_push(&r, &v); }
    { item_t v = mk(99); CHECK(!spsc_ring_push(&r, &v)); }
    CHECK(spsc_ring_pop(&r, &e) && item_ok(&e, 0));
    { item_t v = mk(8); CHECK(spsc_ring_push(&r, &v)); }
    for (uint32_t i = 1; i <= 8; i++) { CHECK(spsc_ring_pop(&r, &e)); CHECK(item_ok(&e, i)); }
}

/** head/tail が uint32_t の上限をまたいでも、件数・満杯・FIFOが正しい。 */
static void test_ring_wraparound(void)
{
    static const uint32_t starts[] = { UINT32_MAX - 3u, UINT32_MAX - 7u, UINT32_MAX, UINT32_MAX - 20u };
    for (unsigned s = 0; s < sizeof(starts) / sizeof(starts[0]); s++) {
        spsc_ring_t r;
        item_t buf[8];
        CHECK(spsc_ring_init(&r, buf, sizeof(item_t), 8));
        atomic_store(&r.head, starts[s]);                    /* 空のまま通し番号だけ上限近くへ（試験専用） */
        atomic_store(&r.tail, starts[s]);
        CHECK(spsc_ring_count(&r) == 0);
        item_t e;
        CHECK(!spsc_ring_pop(&r, &e));
        /* 満杯まで入れて、上限をまたぐ */
        for (uint32_t i = 0; i < 8; i++) { item_t v = mk(i); CHECK(spsc_ring_push(&r, &v)); }
        { item_t v = mk(99); CHECK(!spsc_ring_push(&r, &v)); }
        CHECK(spsc_ring_count(&r) == 8);
        for (uint32_t i = 0; i < 8; i++) { CHECK(spsc_ring_pop(&r, &e)); CHECK(item_ok(&e, i)); }
        CHECK(spsc_ring_count(&r) == 0 && !spsc_ring_pop(&r, &e));
        /* 1つずつ入れて出す（上限を何度もまたぐ） */
        for (uint32_t i = 0; i < 100; i++) {
            item_t v = mk(i);
            CHECK(spsc_ring_push(&r, &v));
            CHECK(spsc_ring_count(&r) == 1);
            CHECK(spsc_ring_pop(&r, &e) && item_ok(&e, i));
        }
    }
}

/* ---- 2スレッドのストレス ---- */
#define STRESS_N 2000000u

static spsc_ring_t g_sr;
static item_t g_sbuf[64];

static void *producer(void *arg)
{
    (void)arg;
    for (uint32_t i = 0; i < STRESS_N; i++) {
        item_t v = mk(i);
        while (!spsc_ring_push(&g_sr, &v)) sched_yield();    /* 満杯なら再試行 */
    }
    return NULL;
}

static void test_ring_two_threads(void)
{
    CHECK(spsc_ring_init(&g_sr, g_sbuf, sizeof(item_t), 64));
    pthread_t th;
    CHECK(pthread_create(&th, NULL, producer, NULL) == 0);
    uint32_t bad = 0, got = 0;
    while (got < STRESS_N) {
        item_t e;
        if (spsc_ring_pop(&g_sr, &e)) {
            if (!item_ok(&e, got)) bad++;                    /* 欠落・重複・順序違い・壊れた中身 */
            got++;
        } else {
            sched_yield();
        }
    }
    pthread_join(th, NULL);
    CHECK(bad == 0);
    CHECK(got == STRESS_N);
    CHECK(spsc_ring_count(&g_sr) == 0);
    item_t e;
    CHECK(!spsc_ring_pop(&g_sr, &e));
}

/* ---- ipc ---- */
static log_record_t mklog(void) { log_record_t r; memset(&r, 0, sizeof(r)); return r; }

static void test_ipc_log_drop_and_seq(void)
{
    ipc_init();
    CHECK(ipc_log_next_seq() == 0 && ipc_log_dropped_total() == 0);
    log_record_t r = mklog(), o;
    CHECK(!ipc_log_pop(&o));
    for (uint32_t i = 0; i < IPC_LOG_QUEUE_CAPACITY; i++) { CHECK(ipc_log_push(&r)); CHECK(r.seq == i && r.dropped_total == 0); }
    for (uint32_t i = 0; i < 10; i++) {                      /* 満杯: 捨てる。待たない */
        CHECK(!ipc_log_push(&r));
        CHECK(r.seq == IPC_LOG_QUEUE_CAPACITY + i);          /* 捨てても通し番号は進む */
        CHECK(r.dropped_total == i);                         /* そのレコード「より前に」捨てた数 */
    }
    CHECK(ipc_log_dropped_total() == 10);
    CHECK(ipc_log_next_seq() == IPC_LOG_QUEUE_CAPACITY + 10u);
    for (uint32_t i = 0; i < IPC_LOG_QUEUE_CAPACITY; i++) { CHECK(ipc_log_pop(&o)); CHECK(o.seq == i && o.dropped_total == 0); }
    CHECK(!ipc_log_pop(&o));
    /* 空いたあとに積むと、seq が飛び（128→138）、dropped_total が10になる: PC側はここで欠落を知る */
    CHECK(ipc_log_push(&r));
    CHECK(ipc_log_pop(&o));
    CHECK(o.seq == IPC_LOG_QUEUE_CAPACITY + 10u && o.dropped_total == 10);
    CHECK(o.seq - (IPC_LOG_QUEUE_CAPACITY - 1u) - 1u == 10);   /* 直前に受けた seq 127 からの飛び = 捨てた数 */
    /* ipc_init で通し番号も捨てた数も0に戻る */
    ipc_init();
    CHECK(ipc_log_next_seq() == 0 && ipc_log_dropped_total() == 0 && !ipc_log_pop(&o));
}

static void test_ipc_cmd_and_reply_queues(void)
{
    ipc_init();
    cmd_msg_t c, o;
    memset(&c, 0, sizeof(c));
    c.type = CMD_SET_PARAM;
    CHECK(!ipc_cmd_pop(&o));
    for (uint32_t i = 0; i < IPC_CMD_QUEUE_CAPACITY; i++) { c.request_id = 100u + i; CHECK(ipc_cmd_push_wait(&c, 0)); }
    c.request_id = 999;
    CHECK(!ipc_cmd_push_wait(&c, 0));                        /* 満杯・timeout 0 は1回だけ試して即 false */
    /* 時間つき: 偽の時計を進めて、時間切れで false（空かないので） */
    const uint32_t t0 = fake_now_us;
    fake_clock_tick_us = 10;
    CHECK(!ipc_cmd_push_wait(&c, 100));
    CHECK((uint32_t)(fake_now_us - t0) >= 100u);             /* 少なくとも timeout_us は待った */
    fake_clock_tick_us = 0;
    /* 空けば入る。順序はFIFO */
    CHECK(ipc_cmd_pop(&o) && o.request_id == 100u);
    CHECK(ipc_cmd_push_wait(&c, 0));
    for (uint32_t i = 1; i < IPC_CMD_QUEUE_CAPACITY; i++) { CHECK(ipc_cmd_pop(&o)); CHECK(o.request_id == 100u + i); }
    CHECK(ipc_cmd_pop(&o) && o.request_id == 999u);
    CHECK(!ipc_cmd_pop(&o));
    CHECK(ipc_cmd_push_wait(&c, 100));                       /* 空いていれば時間があっても待たずに入る */
    CHECK(ipc_cmd_pop(&o));

    /* 返信: 満杯なら捨てる（先に入った分は残る） */
    cmd_reply_t r, ro;
    memset(&r, 0, sizeof(r));
    CHECK(!ipc_reply_pop(&ro));
    for (uint32_t i = 0; i < IPC_REPLY_QUEUE_CAPACITY; i++) { r.request_id = i; r.result = CMD_RESULT_ACCEPTED; CHECK(ipc_reply_push(&r)); }
    r.request_id = 500;
    CHECK(!ipc_reply_push(&r));
    for (uint32_t i = 0; i < IPC_REPLY_QUEUE_CAPACITY; i++) { CHECK(ipc_reply_pop(&ro)); CHECK(ro.request_id == i); }
    CHECK(!ipc_reply_pop(&ro));
    ipc_init();
}

const test_t g_tests_ring[] = {
    { "spsc_ring: 初期化の失敗条件（容量・領域・要素サイズ・未初期化）", test_ring_init_failures },
    { "spsc_ring: 空・満杯・FIFO順・件数", test_ring_basic },
    { "spsc_ring: head/tail が uint32_t の上限をまたいでも正しい", test_ring_wraparound },
    { "spsc_ring: 2スレッド（書く・読む）で欠落・重複・順序違いなし", test_ring_two_threads },
    { "ipc: ログ満杯で捨てる・seqは進む・dropped_total・seqの飛び", test_ipc_log_drop_and_seq },
    { "ipc: コマンド満杯のtimeout・FIFO、返信は満杯なら捨てる", test_ipc_cmd_and_reply_queues },
};
const int g_tests_ring_n = (int)(sizeof(g_tests_ring) / sizeof(g_tests_ring[0]));
