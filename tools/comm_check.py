#!/usr/bin/env python3
"""機体（Pico）との通信の確認用スクリプト。Mac で動く。標準ライブラリだけ。

仕様は docs/step4_comm.md（ワイヤ形式・パラメータIDの表）。

使い方（機体のIPは --host で必ず指定）:
  python3 tools/comm_check.py watch   --host 192.168.1.50      # 種類3（見ているだけ）を5Hzで送り、ログを表示
  python3 tools/comm_check.py control --host 192.168.1.50      # 種類1（操縦）を50Hzで送る。スロットル0・旗なし
  python3 tools/comm_check.py control --host 192.168.1.50 --estop   # 非常停止の旗を付ける（これだけ）
  python3 tools/comm_check.py get --host 192.168.1.50 102      # パラメータを読む（設定TCP）
  python3 tools/comm_check.py set --host 192.168.1.50 102 800  # パラメータを書く（飛行指示待機のときだけ通る）
  python3 tools/comm_check.py selftest                         # エンコード・CRC を固定ベクトルで確かめる（機体不要）

危ない操作（アーム・スロットルを上げる）はこのスクリプトに入れていない。
"""
import argparse
import math
import select
import socket
import struct
import sys
import time
import zlib

PORT_CONTROL = 47001   # Pico が受ける操縦（種類1・3）
PORT_LOG = 47002       # Mac が受けるログ（種類2）
PORT_CONFIG = 47003    # Pico の設定TCP

MAGIC = b"D1"
VERSION = 1
KIND_CONTROL, KIND_LOG, KIND_WATCH = 1, 2, 3

CTRL_FLAG_ARM_REQ = 1 << 0
CTRL_FLAG_DISARM = 1 << 1
CTRL_FLAG_ESTOP = 1 << 2
CTRL_FLAG_TAKEOVER_PID = 1 << 3

LOG_RECORD_FMT = "<3I5H8B18f"   # log_record_t の順（詰める）。102B
LOG_RECORD_LEN = struct.calcsize(LOG_RECORD_FMT)
LOG_MAX_RECORDS = 8

CMD_SET_PARAM, CMD_SELECT_CONTROLLER, CMD_POLICY_CHUNK, CMD_POLICY_COMMIT, CMD_GET_PARAM = 1, 2, 3, 4, 5
REPLY_TYPE = 0x80
RESULT_NAMES = {0: "ACCEPTED", 1: "REJECTED_STATE", 2: "REJECTED_INVALID", 3: "REJECTED_BUSY"}
STATE_NAMES = {0: "BOOT", 1: "WAIT_COMM", 2: "STANDBY", 3: "FLIGHT", 4: "EMERGENCY_DESCENT", 5: "EMERGENCY_STOP"}


def crc32(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


def _header(kind: int) -> bytes:
    return MAGIC + bytes([VERSION, kind])


def _with_crc(body: bytes) -> bytes:
    return body + struct.pack("<I", crc32(body))


def encode_control(seq: int, roll: float, pitch: float, yaw: float, throttle: float, flags: int) -> bytes:
    return _with_crc(_header(KIND_CONTROL) + struct.pack("<I4fI", seq, roll, pitch, yaw, throttle, flags))


def encode_watch(seq: int) -> bytes:
    return _with_crc(_header(KIND_WATCH) + struct.pack("<I", seq))


def decode_log_packet(buf: bytes):
    """ログパケット（種類2）を [record dict, ...] にする。不正なら ValueError。"""
    if len(buf) < 12:
        raise ValueError("短すぎる")
    if buf[0:2] != MAGIC:
        raise ValueError("目印が違う")
    if buf[2] != VERSION:
        raise ValueError("版が違う")
    if buf[3] != KIND_LOG:
        raise ValueError("種類が違う")
    n = buf[4]
    if not 1 <= n <= LOG_MAX_RECORDS or len(buf) != 8 + LOG_RECORD_LEN * n + 4:
        raise ValueError("件数と長さが合わない")
    if struct.unpack_from("<I", buf, len(buf) - 4)[0] != crc32(buf[:-4]):
        raise ValueError("CRCが合わない")
    return [decode_log_record(buf[8 + i * LOG_RECORD_LEN: 8 + (i + 1) * LOG_RECORD_LEN]) for i in range(n)]


LOG_FIELDS = ("seq cycle_start_us dropped_total wake_latency_us proc_us policy_us battery_mv int1_missed "
              "fifo_words state estop_reason descent_reason active_controller takeover_reason flags reserved").split()


def decode_log_record(b: bytes) -> dict:
    v = struct.unpack(LOG_RECORD_FMT, b)
    r = dict(zip(LOG_FIELDS, v[:16]))
    f = v[16:]
    r["attitude"], r["rate"], r["target_att"] = f[0:3], f[3:6], f[6:9]
    r["target_thrust"], r["output"], r["duty"] = f[9], f[10:14], f[14:18]
    return r


def encode_log_record(r: dict) -> bytes:
    return struct.pack(LOG_RECORD_FMT, *[r[k] for k in LOG_FIELDS], *r["attitude"], *r["rate"], *r["target_att"],
                       r["target_thrust"], *r["output"], *r["duty"])


def encode_log_packet(recs) -> bytes:
    return _with_crc(_header(KIND_LOG) + bytes([len(recs), 0, 0, 0]) + b"".join(encode_log_record(r) for r in recs))


# ---- 設定TCP ----

def tcp_frame(body: bytes) -> bytes:
    return struct.pack("<H", len(body)) + body


def encode_set_param(request_id: int, param_id: int, value: float) -> bytes:
    return tcp_frame(struct.pack("<BBHIf", CMD_SET_PARAM, 0, param_id, request_id, value))


def encode_get_param(request_id: int, param_id: int) -> bytes:
    return tcp_frame(struct.pack("<BBHI", CMD_GET_PARAM, 0, param_id, request_id))


def decode_reply(frame: bytes) -> dict:
    """返信（長さ u16 つき14B）を読む。"""
    if len(frame) != 14 or struct.unpack_from("<H", frame, 0)[0] != 12:
        raise ValueError("返信の長さが違う")
    t, result, param_id, request_id, value = struct.unpack_from("<BBHIf", frame, 2)
    if t != REPLY_TYPE:
        raise ValueError("返信の type が違う")
    return {"result": result, "param_id": param_id, "request_id": request_id, "value": value}


# ---- 受信側の統計 ----

class LogStats:
    """1秒ごとの表示用。seq の欠落は seq の飛びで数える。"""

    def __init__(self):
        self.last_seq = None
        self.bad = 0
        self.reset()

    def reset(self):
        self.pkts = 0
        self.recs = 0
        self.gaps = 0          # 飛んだ seq の数（欠落した件数）
        self.last = None       # 最後のレコード
        self.proc_max = 0

    def add(self, recs):
        self.pkts += 1
        for r in recs:
            if self.last_seq is not None:
                d = (r["seq"] - self.last_seq - 1) & 0xFFFFFFFF
                if d < 0x80000000:   # 戻り（再起動など）は欠落に数えない
                    self.gaps += d
            self.last_seq = r["seq"]
            self.recs += 1
            self.proc_max = max(self.proc_max, r["proc_us"])
            self.last = r

    def line(self, elapsed: float) -> str:
        if self.last is None:
            return f"[{elapsed:6.1f}s] ログなし（受信 0 件/秒）bad_pkts={self.bad}"
        r = self.last
        return (f"[{elapsed:6.1f}s] recv={self.recs}/s pkts={self.pkts} gap={self.gaps} dropped_total={r['dropped_total']} "
                f"state={STATE_NAMES.get(r['state'], r['state'])} batt={r['battery_mv']}mV "
                f"proc_us(last/max)={r['proc_us']}/{self.proc_max} seq={r['seq']} bad_pkts={self.bad}")


def run_udp(host: str, kind: str, estop: bool, duration: float):
    """watch / control 共通。ログを受けて1秒ごとに表示し、送るのは種類3（5Hz）か種類1（50Hz）。"""
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    rx.bind(("", PORT_LOG))
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dest = (host, PORT_CONTROL)
    period = 0.02 if kind == "control" else 0.2
    flags = CTRL_FLAG_ESTOP if estop else 0
    stats = LogStats()
    seq = 0
    t0 = time.monotonic()
    next_send = t0
    next_report = t0 + 1.0
    print(f"{'操縦(種類1, 50Hz, スロットル0' + (', ESTOP旗あり' if estop else ', 旗なし') + ')' if kind == 'control' else '見ているだけ(種類3, 5Hz)'}"
          f" -> {host}:{PORT_CONTROL}、ログは :{PORT_LOG} で受信。Ctrl-C で終了")
    try:
        while True:
            now = time.monotonic()
            if duration and now - t0 >= duration:
                break
            if now >= next_send:
                seq = (seq + 1) & 0xFFFFFFFF
                pkt = encode_control(seq, 0.0, 0.0, 0.0, 0.0, flags) if kind == "control" else encode_watch(seq)
                tx.sendto(pkt, dest)
                next_send += period
                if next_send < now:   # 遅れたら取り戻さない
                    next_send = now + period
            if now >= next_report:
                print(stats.line(now - t0))
                stats.reset()
                next_report += 1.0
            wait = max(0.0, min(next_send, next_report) - time.monotonic())
            r, _, _ = select.select([rx], [], [], wait)
            if r:
                data, _addr = rx.recvfrom(2048)
                try:
                    stats.add(decode_log_packet(data))
                except ValueError:
                    stats.bad += 1
    except KeyboardInterrupt:
        pass
    finally:
        rx.close()
        tx.close()


def tcp_request(host: str, frame: bytes, timeout: float = 3.0) -> dict:
    with socket.create_connection((host, PORT_CONFIG), timeout=timeout) as s:
        s.settimeout(timeout)
        s.sendall(frame)
        buf = b""
        while len(buf) < 14:
            chunk = s.recv(14 - len(buf))
            if not chunk:
                raise ConnectionError("返信の前に接続が閉じた（不正なフレーム、または他のクライアントが接続中）")
            buf += chunk
    return decode_reply(buf)


def print_reply(rep: dict):
    print(f"result={RESULT_NAMES.get(rep['result'], rep['result'])} param_id={rep['param_id']} "
          f"request_id={rep['request_id']} value={rep['value']!r}")


# ---- 固定ベクトル（firmware/test/test_comm_wire.c と同じ値） ----

VEC_CONTROL = "44310101443322110000803f000000c00000003f0000803e05000000a92e0de7"
VEC_WATCH = "443101030d0c0b0a81054cb2"
VEC_LOG_REC = ("0403020108070605090000000a000b000c00740e0d000e03000001001100cdcccc3dcdcc4c3e9a99993ecdcccc3e0000003f9a99193f"
               "3333333fcdcc4c3f6666663f0000803fcdcc8c3f9a99993f6666a63f3333b33f0000c03fcdcccc3f9a99d93f6666e63f")
VEC_LOG_PKT = ("44310102010000000403020108070605090000000a000b000c00740e0d000e03000001001100cdcccc3dcdcc4c3e9a99993ecdcccc3e"
               "0000003f9a99193f3333333fcdcc4c3f6666663f0000803fcdcc8c3f9a99993f6666a63f3333b33f0000c03fcdcccc3f9a99d93f6666e63fc236a688")
VEC_SET = "0c000100" "1400" "04030201" "0000c03f"          # 長さ12 + SET_PARAM id=20 req=0x01020304 value=1.5
VEC_GET = "0800" "0500" "6600" "07000000"                  # GET_PARAM id=102 req=7
VEC_REPLY = "0c00" "80" "00" "1400" "05000000" "00002040"  # ACCEPTED id=20 req=5 value=2.5


def selftest() -> int:
    fails = []

    def check(name, cond):
        if not cond:
            fails.append(name)
            print("FAIL", name)

    check("crc32('123456789')", crc32(b"123456789") == 0xCBF43926)
    check("crc32('')", crc32(b"") == 0)
    check("control 固定ベクトル", encode_control(0x11223344, 1.0, -2.0, 0.5, 0.25, 5).hex() == VEC_CONTROL)
    check("watch 固定ベクトル", encode_watch(0x0A0B0C0D).hex() == VEC_WATCH)
    recs = decode_log_packet(bytes.fromhex(VEC_LOG_PKT))
    r = recs[0]
    check("log 件数", len(recs) == 1)
    check("log 項目", r["seq"] == 0x01020304 and r["cycle_start_us"] == 0x05060708 and r["dropped_total"] == 9
          and r["proc_us"] == 11 and r["battery_mv"] == 3700 and r["state"] == 3 and r["flags"] == 0x11)
    check("log 浮動小数", math.isclose(r["attitude"][0], 0.1, rel_tol=1e-6) and math.isclose(r["duty"][3], 1.8, rel_tol=1e-6))
    check("log レコード 固定ベクトル", encode_log_record(r).hex() == VEC_LOG_REC and LOG_RECORD_LEN == 102)
    check("log パケット 固定ベクトル", encode_log_packet(recs).hex() == VEC_LOG_PKT)
    eight = encode_log_packet(recs * 8)
    check("log 8件 = 828B", len(eight) == 828 and len(decode_log_packet(eight)) == 8)
    bad = bytearray(bytes.fromhex(VEC_LOG_PKT))
    bad[20] ^= 1
    try:
        decode_log_packet(bytes(bad))
        check("log CRC不正を拒否", False)
    except ValueError:
        pass
    check("TCP SET_PARAM", encode_set_param(0x01020304, 20, 1.5).hex() == VEC_SET)
    check("TCP GET_PARAM", encode_get_param(7, 102).hex() == VEC_GET)
    rep = decode_reply(bytes.fromhex(VEC_REPLY))
    check("TCP 返信", rep == {"result": 0, "param_id": 20, "request_id": 5, "value": 2.5})
    print("selftest OK" if not fails else f"selftest NG: {len(fails)} 件")
    return 0 if not fails else 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="機体との通信の確認（docs/step4_comm.md）")
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name, helptext in (("watch", "見ているだけ（種類3、5Hz）を送り、ログを表示"),
                           ("control", "操縦（種類1、50Hz、スロットル0・旗なし）を送り、ログを表示")):
        p = sub.add_parser(name, help=helptext)
        p.add_argument("--host", required=True, help="機体のIP")
        p.add_argument("--duration", type=float, default=0.0, help="この秒数で終わる（既定: Ctrl-C まで）")
        if name == "control":
            p.add_argument("--estop", action="store_true", help="非常停止の旗を付ける（電源を入れ直すまで戻らない）")
    p = sub.add_parser("get", help="パラメータを読む（設定TCP）")
    p.add_argument("--host", required=True, help="機体のIP")
    p.add_argument("id", type=lambda s: int(s, 0), help="パラメータID（表は docs/step4_comm.md）")
    p = sub.add_parser("set", help="パラメータを書く（飛行指示待機のときだけ受け付ける）")
    p.add_argument("--host", required=True, help="機体のIP")
    p.add_argument("id", type=lambda s: int(s, 0))
    p.add_argument("value", type=float)
    sub.add_parser("selftest", help="エンコード・CRC の固定ベクトル確認（機体不要）")
    args = ap.parse_args(argv)

    if args.cmd == "selftest":
        return selftest()
    if args.cmd in ("watch", "control"):
        run_udp(args.host, args.cmd, getattr(args, "estop", False), args.duration)
        return 0
    if not 0 <= args.id <= 0xFFFF:
        ap.error("ID は 0..65535")
    req = int(time.time() * 1000) & 0xFFFFFFFF
    frame = encode_get_param(req, args.id) if args.cmd == "get" else encode_set_param(req, args.id, args.value)
    try:
        rep = tcp_request(args.host, frame)
    except (OSError, ValueError) as e:
        print("エラー:", e, file=sys.stderr)
        return 1
    print_reply(rep)
    return 0 if rep["result"] == 0 else 2


if __name__ == "__main__":
    sys.exit(main())
