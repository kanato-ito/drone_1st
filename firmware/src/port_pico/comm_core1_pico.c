/**
 * @file comm_core1_pico.c
 * @brief コア1の通信本体（comm_core1.h）。Pico SDK の cyw43 / lwIP に触る（ポート層）。
 *
 * pico_cyw43_arch_lwip_poll を使う。コア1のループで cyw43_arch_poll() を回し、lwIP のコールバックは
 * すべてそのループの中（コア1）で走る。割り込みを使う background 版にしないので、lwIP のロックは要らない。
 * ワイヤ形式の変換は src/comm_wire.c（純粋C、ホストで試験済み）。仕様は docs/step4_comm.md。
 *
 * やること:
 *   - UDP 47001 受信: 種類1（操縦）→ mailbox_write と非常停止・ディスアームの旗、種類3（見ているだけ）→ 送り先IPの記録だけ。
 *     操縦は packet_seq が新しいものだけメールボックスに書く（同じ・少し古い番号は捨てる。src/ctrl_seq.c、提案）。旗は捨てるパケットでも伝える。
 *   - ログ送信: ipc_log_pop で取り出し、8件たまるか最初の1件から20ms経ったら、最後に有効な種類1/3の送り元IPの47002へ。
 *   - TCP 47003（同時に1クライアント）: フレーム → cmd_msg_t → ipc_cmd_push_wait(cmd, 0)、満杯なら1件保留して再試行。
 *     ipc_reply_pop → 接続中のクライアントへ。
 *   - Wi-Fi（ステーション）。接続は wifi_* の節にまとめてある（AP にするときはそこだけ替える）。
 *   - USB（stdio）に1秒に1回の状態表示。printf はコア1だけが使う。stdio の初期化はコア0（apps/drone_fw.c）。
 *     SDK 2.3.1 の stdio_usb_init は既定のタイマー（default alarm pool）を持つコア＝コア0 でしか初期化しない（コア1で呼ぶと何もせず false を返す）ため。
 * 通信途絶の判定はしない（コア0の仕事）。
 */
#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "hardware/sync.h"

#include "lwip/ip_addr.h"
#include "lwip/pbuf.h"
#include "lwip/tcp.h"
#include "lwip/udp.h"

#include "comm_core1.h"
#include "comm_wire.h"
#include "ctrl_seq.h"
#include "ipc.h"
#include "mailbox.h"

#ifndef WIFI_SSID
#error "WIFI_SSID が未定義。firmware/wifi_secrets.cmake を作る（wifi_secrets.cmake.example を参照）"
#endif
#ifndef WIFI_PASSWORD
#error "WIFI_PASSWORD が未定義。firmware/wifi_secrets.cmake を作る（wifi_secrets.cmake.example を参照）"
#endif

/* ---------------------------------------------------------------- 定数・状態 */

#define LOG_BATCH_TIMEOUT_US   20000u   /* 最初の1件からこの時間たったら、8件に満たなくても送る */
#define LOG_POPS_PER_LOOP      32u      /* 1回のループで取り出す上限（ほかの処理を止めない） */
#define WIFI_RETRY_DOWN_MS     5000u    /* 切れている・失敗のとき、この間隔で接続をやり直す */
#define WIFI_RETRY_JOINING_MS  20000u   /* つなぎ中（IP待ち）はこれだけ待ってからやり直す */
#define REPORT_PERIOD_US       1000000u
#define LOOP_STALL_US          100000u  /* 調査用: ループ1回がこれを超えたら停止と数える（ログのキューは約136msであふれる） */
#define TCP_KEEP_IDLE_MS       10000u   /* 相手が消えた接続を片付ける: 10秒無通信→2秒おきに3回確認 */
#define TCP_KEEP_INTVL_MS      2000u
#define TCP_KEEP_COUNT         3u

typedef struct {
    uint32_t ctrl_rx;          /* 有効な操縦パケット */
    uint32_t watch_rx;         /* 有効な「見ているだけ」 */
    uint32_t bad_ctrl;         /* 不正（種類1） */
    uint32_t bad_watch;        /* 不正（種類3） */
    uint32_t bad_other;        /* 不正（種類が読めない・1,3以外） */
    uint32_t log_pkts;         /* 送ったログパケット数 */
    uint32_t log_sent;         /* 送ったログの件数 */
    uint32_t log_drop_nodest;  /* 送り先が決まっておらず、ポップして捨てた件数 */
    uint32_t log_drop_send;    /* 送れなかった（リンク断・メモリ不足など）件数 */
    uint32_t tcp_accepted;
    uint32_t tcp_refused;      /* 2つ目の接続を断った回数 */
    uint32_t tcp_cmds;         /* コマンドキューへ積んだ数 */
    uint32_t tcp_replies;
    uint32_t tcp_replies_dropped;
    uint32_t tcp_bad;          /* 不正なフレーム等で接続を閉じた回数 */
    /* 操縦パケットの packet_seq の判定（ctrl_seq、提案）。dup・old はメールボックスに書かずに捨てた数 */
    uint32_t ctrl_dup;         /* 前と同じ packet_seq（同じパケットが2回届いた） */
    uint32_t ctrl_old;         /* 少し古い packet_seq（順番が入れ替わった） */
    uint32_t ctrl_gap;         /* packet_seq の飛びの合計（届かなかった数） */
    uint32_t ctrl_dt_max_us;   /* 操縦パケットを受け取った間隔の最大（1秒ごとの表示で0に戻す） */
    /* 提案（調査用）: コア1のループの重さ。1秒ごとの表示で0に戻す。ログのキュー（128件=約136ms）があふれる原因を見る */
    uint32_t loop_max_us;      /* ループ1回の時間の最大 */
    uint32_t loops;            /* ループの回数 */
    /* 提案（調査用）: 起動からの累計。0に戻さないので、USB を見ていない間の停止も残る */
    uint32_t boot_loop_max_us; /* ループ1回の時間の最大 */
    uint32_t boot_stalls;      /* LOOP_STALL_US を超えたループの回数 */
    uint32_t boot_usb_max_us;  /* report の printf 1回の時間の最大（USB の相手が読まないと約20ms待つ。CMakeLists.txt の PICO_STDIO_USB_STDOUT_TIMEOUT_US） */
} comm_stats_t;

static comm_stats_t s_st;

/* packet_seq の判定の状態と、受け取った間隔の計測 */
static ctrl_seq_t s_ctrl_seq;   /* 0 で初期化 = まだ何も受け入れていない（ctrl_seq_init と同じ） */
static bool s_ctrl_seen;
static uint32_t s_ctrl_last_us;

/* 送り先（最後に有効な種類1か3を送ってきた相手のIP） */
static ip_addr_t s_dest;
static bool s_dest_valid;

static struct udp_pcb *s_ctrl_pcb;   /* 47001 受信 */
static struct udp_pcb *s_log_pcb;    /* ログ送信 */

/* ログのまとめ */
static log_record_t s_batch[COMM_LOG_MAX_RECORDS];
static uint32_t s_batch_n;
static uint32_t s_batch_first_us;

/* 設定TCP */
static struct tcp_pcb *s_listen;
static struct tcp_pcb *s_client;
static uint8_t s_rx[TCP_WND];        /* 受信バッファ。窓と同じ大きさ（lwipopts.h） */
static size_t s_rx_len;
static cmd_msg_t s_pending;          /* コマンドキューが満杯で積めなかった1件 */
static bool s_pending_valid;

/* ---------------------------------------------------------------- Wi-Fi
 * ステーション（家のルーターにつなぐ）。IPはルーター側で固定し、Pico は DHCP のまま。
 * AP にするときは、この節（wifi_start / wifi_service / wifi_link_up / wifi_ip_string）だけを替える。 */

static uint32_t s_wifi_last_try_ms;
static bool s_wifi_was_up;

static uint32_t now_ms(void) { return to_ms_since_boot(get_absolute_time()); }

static void wifi_begin_connect(void)
{
    /* 非同期。結果は cyw43_tcpip_link_status で見る */
    (void)cyw43_arch_wifi_connect_async(WIFI_SSID, WIFI_PASSWORD, CYW43_AUTH_WPA2_AES_PSK);
    s_wifi_last_try_ms = now_ms();
}

/** Wi-Fi の準備（cyw43_arch_init の後に1回）。つなぎ始める。 */
static void wifi_start(void)
{
    cyw43_arch_enable_sta_mode();
    wifi_begin_connect();
}

static int wifi_link_status(void)
{
    return cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
}

static bool wifi_link_up(void)
{
    return wifi_link_status() == CYW43_LINK_UP;
}

static const char *wifi_status_name(int st)
{
    switch (st) {
    case CYW43_LINK_DOWN:    return "down";
    case CYW43_LINK_JOIN:    return "join";
    case CYW43_LINK_NOIP:    return "noip";
    case CYW43_LINK_UP:      return "up";
    case CYW43_LINK_FAIL:    return "fail";
    case CYW43_LINK_NONET:   return "nonet(ssid?)";
    case CYW43_LINK_BADAUTH: return "badauth";
    default:                 return "?";
    }
}

/* 自分のIPを文字列にする。ip4addr_ntoa は毎回同じ内部の置き場を返すので、同じ printf で dest と並べると
 * 両方が後の値になる。自分専用の置き場に書く ip4addr_ntoa_r を使う。 */
static const char *wifi_ip_string(void)
{
    static char buf[IP4ADDR_STRLEN_MAX];
    return ip4addr_ntoa_r(netif_ip4_addr(&cyw43_state.netif[CYW43_ITF_STA]), buf, (int)sizeof(buf));
}

static void tcp_client_abort(void);

/** リンクの監視。落ちたら数秒おきにつなぎ直す。落ちた瞬間に設定TCPのクライアントは捨てる。 */
static void wifi_service(void)
{
    const int st = wifi_link_status();
    const bool up = (st == CYW43_LINK_UP);
    if (s_wifi_was_up && !up) tcp_client_abort();   /* 古い接続を残さない */
    s_wifi_was_up = up;
    if (up) return;
    const uint32_t wait = (st == CYW43_LINK_JOIN || st == CYW43_LINK_NOIP) ? WIFI_RETRY_JOINING_MS : WIFI_RETRY_DOWN_MS;
    if ((uint32_t)(now_ms() - s_wifi_last_try_ms) >= wait) wifi_begin_connect();
}

/* ---------------------------------------------------------------- UDP受信（操縦47001） */

static void count_bad_udp(uint8_t kind)
{
    if (kind == COMM_KIND_CONTROL) s_st.bad_ctrl++;
    else if (kind == COMM_KIND_WATCH) s_st.bad_watch++;
    else s_st.bad_other++;
}

/* 操縦パケットの番号を判定して数える。受け入れるとき true（メールボックスに書く）。
 * 受け取った間隔（dtmax）は、捨てるものも含めて届いたパケット全部で測る。 */
static bool ctrl_seq_service(uint32_t seq)
{
    const uint32_t now = time_us_32();
    if (s_ctrl_seen) {
        const uint32_t dt = now - s_ctrl_last_us;
        if (dt > s_st.ctrl_dt_max_us) s_st.ctrl_dt_max_us = dt;
    }
    s_ctrl_seen = true;
    s_ctrl_last_us = now;

    uint32_t skipped = 0;
    /* 時刻は now_ms()（起動からの ms）。time_us_32()/1000 は約71分で 32bit の巻き戻りと合わない形で戻るので使わない */
    const ctrl_seq_result_t r = ctrl_seq_check(&s_ctrl_seq, seq, now_ms(), &skipped);
    if (r == CTRL_SEQ_DUP) s_st.ctrl_dup++;
    else if (r == CTRL_SEQ_OLD) s_st.ctrl_old++;
    s_st.ctrl_gap += skipped;
    return ctrl_seq_accepted(r);
}

static void udp_recv_cb(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *addr, u16_t port)
{
    (void)arg; (void)pcb; (void)port;
    if (p == NULL) return;
    uint8_t buf[COMM_UDP_IN_MAX_LEN];
    if (p->tot_len > sizeof(buf)) {
        /* 受け取れる最大より長い。種類のバイトが読めれば種類ごとに数える */
        uint8_t kind = 0;
        if (p->tot_len >= COMM_HEADER_LEN) (void)pbuf_copy_partial(p, &kind, 1, 3);
        count_bad_udp(kind);
        pbuf_free(p);
        return;
    }
    const size_t len = p->tot_len;
    (void)pbuf_copy_partial(p, buf, (u16_t)len, 0);

    comm_udp_in_t in;
    const comm_dec_result_t r = comm_decode_udp_in(buf, len, &in);
    if (r != COMM_DEC_OK) {
        count_bad_udp(in.kind);
        pbuf_free(p);
        return;
    }
    /* 有効な種類1か3: ログの送り先を更新 */
    ip_addr_copy(s_dest, *addr);
    s_dest_valid = true;

    if (in.kind == COMM_KIND_CONTROL) {
        s_st.ctrl_rx++;
        if (ctrl_seq_service(in.control.packet_seq)) {
            /* コア1の割り込みを止めて書く（mailbox.h の約束。書く途中でコア1の割り込みが入らないように） */
            const uint32_t irq = save_and_disable_interrupts();
            (void)mailbox_write(&in.control);
            restore_interrupts(irq);
        }
        /* sim/c/fcsim.c と同じ考え方: 旗付きなら ipc_flags にも出す（コア0が必ず気づけるように）。
         * 安全側なので、番号の判定で捨てたパケットの旗も伝える */
        if (in.control.flags & CTRL_FLAG_ESTOP) ipc_flags_request_estop(ipc_flags());
        if (in.control.flags & CTRL_FLAG_DISARM) ipc_flags_request_disarm(ipc_flags());
    } else {
        s_st.watch_rx++;   /* mailbox には書かない（通信途絶の判定に数えない） */
    }
    pbuf_free(p);
}

/* ---------------------------------------------------------------- ログ送信（47002） */

/** s_batch を1パケットで送る。送れなければ件数を log_drop_send に数える。 */
static void log_flush(void)
{
    const uint32_t n = s_batch_n;
    if (n == 0) return;
    s_batch_n = 0;
    bool ok = false;
    if (s_dest_valid && wifi_link_up()) {
        const u16_t len = (u16_t)(COMM_LOG_HEADER_LEN + n * COMM_LOG_RECORD_LEN + COMM_CRC_LEN);
        struct pbuf *pb = pbuf_alloc(PBUF_TRANSPORT, len, PBUF_RAM);
        if (pb != NULL) {
            if (comm_encode_log_packet(s_batch, n, (uint8_t *)pb->payload, len) == len) {
                ok = (udp_sendto(s_log_pcb, pb, &s_dest, COMM_PORT_LOG_UDP) == ERR_OK);
            }
            pbuf_free(pb);
        }
    }
    if (ok) { s_st.log_pkts++; s_st.log_sent += n; }
    else    { s_st.log_drop_send += n; }
}

static void log_service(void)
{
    const uint32_t now = time_us_32();
    for (uint32_t i = 0; i < LOG_POPS_PER_LOOP; i++) {
        if (!ipc_log_pop(&s_batch[s_batch_n])) break;
        if (!s_dest_valid) { s_st.log_drop_nodest++; continue; }   /* まだ誰からも来ていない: 捨てて数える */
        if (s_batch_n == 0) s_batch_first_us = now;
        s_batch_n++;
        if (s_batch_n >= COMM_LOG_MAX_RECORDS) log_flush();
    }
    if (s_batch_n > 0 && (uint32_t)(now - s_batch_first_us) >= LOG_BATCH_TIMEOUT_US) log_flush();
}

/* ---------------------------------------------------------------- 設定TCP（47003） */

/** 接続を片付ける（あとの状態を空に）。pcb は呼び出し側が閉じる／もう無い。 */
static void tcp_client_reset(void)
{
    s_client = NULL;
    s_rx_len = 0;
    s_pending_valid = false;   /* 接続が切れたら、積めなかった1件も捨てる */
}

static void tcp_client_abort(void)
{
    if (s_client == NULL) return;
    struct tcp_pcb *pcb = s_client;
    tcp_client_reset();
    tcp_arg(pcb, NULL);
    tcp_recv(pcb, NULL);
    tcp_err(pcb, NULL);
    tcp_abort(pcb);
}

static void tcp_client_close(void)
{
    if (s_client == NULL) return;
    struct tcp_pcb *pcb = s_client;
    tcp_client_reset();
    tcp_arg(pcb, NULL);
    tcp_recv(pcb, NULL);
    tcp_err(pcb, NULL);
    if (tcp_close(pcb) != ERR_OK) tcp_abort(pcb);
}

static err_t tcp_recv_cb(void *arg, struct tcp_pcb *tpcb, struct pbuf *p, err_t err)
{
    (void)arg; (void)err;
    if (p == NULL) {   /* 相手が閉じた */
        if (tpcb == s_client) tcp_client_close();
        return ERR_OK;
    }
    if (tpcb != s_client) { pbuf_free(p); return ERR_OK; }
    /* 窓（TCP_WND）はバッファと同じ大きさで、取り出した分だけ開くので、ここであふれることはない。念のため */
    if (p->tot_len > sizeof(s_rx) - s_rx_len) {
        pbuf_free(p);
        s_st.tcp_bad++;
        tcp_client_abort();
        return ERR_ABRT;
    }
    (void)pbuf_copy_partial(p, s_rx + s_rx_len, p->tot_len, 0);
    s_rx_len += p->tot_len;
    pbuf_free(p);
    return ERR_OK;
}

static void tcp_err_cb(void *arg, err_t err)
{
    (void)arg; (void)err;
    tcp_client_reset();   /* lwIP が pcb を解放済み */
}

static err_t tcp_accept_cb(void *arg, struct tcp_pcb *newpcb, err_t err)
{
    (void)arg;
    if (err != ERR_OK || newpcb == NULL) return ERR_VAL;
    if (s_client != NULL) {   /* 同時に1クライアント。2つ目は断る */
        s_st.tcp_refused++;
        tcp_abort(newpcb);
        return ERR_ABRT;
    }
    s_client = newpcb;
    s_rx_len = 0;
    s_pending_valid = false;
    s_st.tcp_accepted++;
    /* 前の接続の返信が残っていたら捨てる */
    cmd_reply_t stale;
    while (ipc_reply_pop(&stale)) { }
    tcp_arg(newpcb, NULL);
    tcp_recv(newpcb, tcp_recv_cb);
    tcp_err(newpcb, tcp_err_cb);
    tcp_nagle_disable(newpcb);
    ip_set_option(newpcb, SOF_KEEPALIVE);
    newpcb->keep_idle = TCP_KEEP_IDLE_MS;
    newpcb->keep_intvl = TCP_KEEP_INTVL_MS;
    newpcb->keep_cnt = TCP_KEEP_COUNT;
    return ERR_OK;
}

/** フレームを取り出してコマンドキューへ、返信を接続へ。ループごとに呼ぶ。 */
static void tcp_service(void)
{
    if (s_client == NULL) {
        /* 接続していないとき、返信は捨てる */
        cmd_reply_t dummy;
        while (ipc_reply_pop(&dummy)) s_st.tcp_replies_dropped++;
        return;
    }

    /* 1. 保留中の1件を再試行（その間はTCPの読み込みを進めない。UDPと cyw43 は止まらない） */
    if (s_pending_valid && ipc_cmd_push_wait(&s_pending, 0)) {
        s_pending_valid = false;
        s_st.tcp_cmds++;
    }

    /* 2. 受信バッファから1フレームずつ */
    while (!s_pending_valid && s_rx_len > 0) {
        size_t used = 0;
        cmd_msg_t cmd;
        const comm_tcp_parse_t r = comm_tcp_parse_frame(s_rx, s_rx_len, &used, &cmd);
        if (r == COMM_TCP_NEED_MORE) break;
        if (r == COMM_TCP_BAD) {   /* 不正なフレームは接続を閉じる */
            s_st.tcp_bad++;
            tcp_client_close();
            return;
        }
        memmove(s_rx, s_rx + used, s_rx_len - used);
        s_rx_len -= used;
        tcp_recved(s_client, (u16_t)used);   /* 取り出した分だけ窓を開く */
        if (ipc_cmd_push_wait(&cmd, 0)) {
            s_st.tcp_cmds++;
        } else {
            s_pending = cmd;                 /* 満杯: 1件保留して次のループで再試行 */
            s_pending_valid = true;
        }
    }

    /* 3. 返信 */
    cmd_reply_t rp;
    uint8_t frame[COMM_TCP_REPLY_FRAME_LEN];
    bool wrote = false;
    while (ipc_reply_pop(&rp)) {
        if (comm_encode_tcp_reply(&rp, frame, sizeof(frame)) == sizeof(frame) &&
            tcp_sndbuf(s_client) >= sizeof(frame) &&
            tcp_write(s_client, frame, sizeof(frame), TCP_WRITE_FLAG_COPY) == ERR_OK) {
            s_st.tcp_replies++;
            wrote = true;
        } else {
            s_st.tcp_replies_dropped++;
        }
    }
    if (wrote) (void)tcp_output(s_client);
}

/* ---------------------------------------------------------------- 起動 */

static bool net_setup(void)
{
    /* 操縦の受信 */
    s_ctrl_pcb = udp_new();
    if (s_ctrl_pcb == NULL || udp_bind(s_ctrl_pcb, IP_ANY_TYPE, COMM_PORT_CONTROL_UDP) != ERR_OK) return false;
    udp_recv(s_ctrl_pcb, udp_recv_cb, NULL);
    /* ログの送信（受信はしない） */
    s_log_pcb = udp_new();
    if (s_log_pcb == NULL) return false;
    /* 設定TCPのサーバ */
    struct tcp_pcb *pcb = tcp_new();
    if (pcb == NULL || tcp_bind(pcb, IP_ANY_TYPE, COMM_PORT_CONFIG_TCP) != ERR_OK) return false;
    s_listen = tcp_listen(pcb);   /* pcb は解放され、聞き取り専用の pcb が返る */
    if (s_listen == NULL) { tcp_abort(pcb); return false; }
    tcp_accept(s_listen, tcp_accept_cb);
    return true;
}

static void report(uint32_t sec)
{
    const int st = wifi_link_status();
    int32_t rssi = 0;
    if (st == CYW43_LINK_UP && cyw43_wifi_get_rssi(&cyw43_state, &rssi) != 0) rssi = 0;   /* 読めなければ 0 */
    const uint32_t t_usb = time_us_32();
    printf("[comm %us] wifi=%s ip=%s rssi=%d loopmax=%uus loops=%u boot(loopmax/stall/usbmax)=%ums/%u/%ums | rx ctrl=%u dup=%u old=%u gap=%u dtmax=%ums watch=%u bad(c/w/o)=%u/%u/%u"
           " | log sent=%u pkts=%u drop(nodest/send)=%u/%u q_drop=%u dest=%s"
           " | tcp %s acc=%u ref=%u cmd=%u rep=%u repdrop=%u bad=%u\n",
           (unsigned)sec, wifi_status_name(st), st == CYW43_LINK_UP ? wifi_ip_string() : "-", (int)rssi,
           (unsigned)s_st.loop_max_us, (unsigned)s_st.loops,
           (unsigned)(s_st.boot_loop_max_us / 1000u), (unsigned)s_st.boot_stalls, (unsigned)(s_st.boot_usb_max_us / 1000u),
           (unsigned)s_st.ctrl_rx, (unsigned)s_st.ctrl_dup, (unsigned)s_st.ctrl_old, (unsigned)s_st.ctrl_gap,
           (unsigned)(s_st.ctrl_dt_max_us / 1000u),
           (unsigned)s_st.watch_rx, (unsigned)s_st.bad_ctrl, (unsigned)s_st.bad_watch, (unsigned)s_st.bad_other,
           (unsigned)s_st.log_sent, (unsigned)s_st.log_pkts, (unsigned)s_st.log_drop_nodest, (unsigned)s_st.log_drop_send,
           (unsigned)ipc_log_dropped_total(), s_dest_valid ? ip4addr_ntoa(&s_dest) : "-",
           s_client ? "client" : "idle", (unsigned)s_st.tcp_accepted, (unsigned)s_st.tcp_refused, (unsigned)s_st.tcp_cmds,
           (unsigned)s_st.tcp_replies, (unsigned)s_st.tcp_replies_dropped, (unsigned)s_st.tcp_bad);
    const uint32_t dt_usb = time_us_32() - t_usb;
    if (dt_usb > s_st.boot_usb_max_us) s_st.boot_usb_max_us = dt_usb;
    s_st.ctrl_dt_max_us = 0;   /* 間隔の最大は1秒ごと */
    s_st.loop_max_us = 0;
    s_st.loops = 0;
}

void comm_core1_entry(void)
{
    if (cyw43_arch_init() != 0) {
        for (;;) {
            printf("[comm] cyw43_arch_init 失敗\n");
            sleep_ms(1000);
        }
    }
    wifi_start();
    const bool net_ok = net_setup();
    if (!net_ok) printf("[comm] UDP/TCP の準備に失敗（メモリ不足？）。通信なしで続ける\n");

    uint32_t last_report_us = time_us_32();
    uint32_t sec = 0;
    uint32_t loop_start_us = time_us_32();
    for (;;) {
        /* 調査用: 前のループ1回の時間（report の printf の時間も含む） */
        const uint32_t t_loop = time_us_32();
        const uint32_t dt_loop = t_loop - loop_start_us;
        if (dt_loop > s_st.loop_max_us) s_st.loop_max_us = dt_loop;
        if (dt_loop > s_st.boot_loop_max_us) s_st.boot_loop_max_us = dt_loop;
        if (dt_loop > LOOP_STALL_US) s_st.boot_stalls++;
        s_st.loops++;
        loop_start_us = t_loop;

        cyw43_arch_poll();    /* lwIP のコールバック（UDP受信・TCP）はすべてここで走る */
        wifi_service();
        if (net_ok) {
            log_service();
            tcp_service();
        }
        const uint32_t now = time_us_32();
        if ((uint32_t)(now - last_report_us) >= REPORT_PERIOD_US) {
            last_report_us = now;
            sec++;
            report(sec);
        }
    }
}
