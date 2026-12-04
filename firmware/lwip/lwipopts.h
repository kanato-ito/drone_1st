/**
 * @file lwipopts.h
 * @brief lwIP の設定（コア1の通信 drone_fw 用）。pico_cyw43_arch_lwip_poll（NO_SYS=1）の最小構成。
 *
 * このファイルは自分で書いた（lwIP の設定項目の名前と意味は lwIP の opt.h による。値は下の理由で選んだ）。
 * 使うのは UDP2本（操縦の受信47001・ログの送信）、TCPサーバ1本（47003、同時に1クライアント）、DHCP クライアント。
 * DNS・IPv6・ソケット・netconn は使わない。lwIP のコールバックはすべてコア1の cyw43_arch_poll() の中で走る。
 */
#ifndef LWIPOPTS_H
#define LWIPOPTS_H

/* ---- 動かし方 ---- */
#define NO_SYS                      1      /* OSなし（poll 方式。スレッド・ロックなし） */
#define LWIP_SOCKET                 0
#define LWIP_NETCONN                0
#define LWIP_TIMEVAL_PRIVATE        0

/* ---- メモリ ---- */
#define MEM_LIBC_MALLOC             0
#define MEM_ALIGNMENT               4
#define MEM_SIZE                    16000  /* ログ828Bのパケットを作って捨てる分と TCP の送信に余裕を見る */
#define MEMP_NUM_UDP_PCB            6      /* 操縦受信・ログ送信・DHCP に余裕 */
#define MEMP_NUM_TCP_PCB            4
#define MEMP_NUM_TCP_PCB_LISTEN     2
#define MEMP_NUM_TCP_SEG            16
#define MEMP_NUM_ARP_QUEUE          10
#define PBUF_POOL_SIZE              24

/* ---- プロトコル ---- */
#define LWIP_IPV4                   1
#define LWIP_IPV6                   0
#define LWIP_ARP                    1
#define LWIP_ETHERNET               1
#define LWIP_ICMP                   1      /* ping で確認できるように */
#define LWIP_RAW                    0
#define LWIP_UDP                    1
#define LWIP_TCP                    1
#define LWIP_DHCP                   1      /* 家のルーターのDHCPで取る（固定はルーター側） */
#define LWIP_DNS                    0
#define LWIP_IGMP                   0
#define LWIP_AUTOIP                 0
#define DHCP_DOES_ARP_CHECK         0      /* 取得を速く */
#define LWIP_DHCP_DOES_ACD_CHECK    0

/* ---- TCP ----
 * TCP_WND は受信バッファ（comm_core1_pico.c の s_rx）と同じ大きさ。アプリが取り出した分だけ
 * tcp_recved() で窓を開くので、バッファからあふれない（コマンドが満杯で保留中は読み込みが止まる）。 */
#define TCP_MSS                     1460
#define TCP_WND                     (2 * TCP_MSS)
#define TCP_SND_BUF                 (2 * TCP_MSS)
#define TCP_SND_QUEUELEN            ((4 * (TCP_SND_BUF) + (TCP_MSS - 1)) / (TCP_MSS))
#define LWIP_TCP_KEEPALIVE          1      /* 相手が消えたまま接続が残って「2つ目は断る」で塞がるのを防ぐ */

/* ---- ネットワークインターフェース ---- */
#define LWIP_NETIF_STATUS_CALLBACK  1
#define LWIP_NETIF_LINK_CALLBACK    1
#define LWIP_NETIF_HOSTNAME         1
#define LWIP_NETIF_TX_SINGLE_PBUF   1      /* cyw43 は1つのつながったバッファで送る */
#define LWIP_CHKSUM_ALGORITHM       3

/* ---- 統計・診断は使わない（RAMと時間の節約） ---- */
#define MEM_STATS                   0
#define SYS_STATS                   0
#define MEMP_STATS                  0
#define LINK_STATS                  0
#define LWIP_STATS                  0
#define LWIP_PROVIDE_ERRNO          1

#endif /* LWIPOPTS_H */
