#!/usr/bin/env python3
"""
can_lab_server.py — ESP32 CAN 回环试验台的 PC 侧控制台服务器
                    （静态页面 + JSON API + 串口桥接 + 日志解析 + 吞吐采样）

==================================================================
这是什么
==================================================================
一个"测试夹具"，不是通用 HTTP 服务器。它同时干四件事：

  1) 当**串口桥接**：后台线程读 COM4@115200（独占），把设备打印的每一行
     送进解析器；打开时把 DTR/RTS 置为无效电平，避免把板子按在复位状态。

  2) 当**日志解析器**：把固件按契约打印的 `[tag] k=v …` 行解析成结构化状态
     （设备配置 / 收发统计 / 链路健康 / 事件 / 突发结果）。解析函数
     `parse_line(state, line)` 是独立纯函数，可离线单测（tests/test_parse_log.py）。

  3) 当**采样器**：每次网页轮询 /api/state 时算一次 rx 帧率与回环延迟平均值，
     攒成最近 60 秒的曲线数据（不落盘、不引外部依赖）。

  4) 当**页面服务器**：返回 tools/can_lab_page.html（按 mtime 重新加载，改完
     刷新浏览器即生效，不用重启服务器）。

串口独占提醒：本服务器开着时，Arduino IDE 串口监视器 / monitor.ps1 都会报
Access denied；Ctrl+C 退出即释放。

==================================================================
用法
==================================================================
    python can_lab_server.py                              # COM4 + 8090
    python can_lab_server.py --serial COM4 --port 8090
    python can_lab_server.py --no-serial                  # 不开串口（页面仍可用）
    python can_lab_server.py --no-serial --simulate       # 无硬件自检：造日志喂解析器
    python can_lab_server.py --serial COM99 --no-serial   # 页面显示"串口不可用"

    --serial     串口（默认 COM4）
    --baud       波特率（默认 115200）
    --port       网页端口（默认 8090；8080 被系统占用、8081 被 ota_lab 占用）
    --bind       绑定地址（默认 127.0.0.1）
    --no-serial  不打开串口（只提供页面 + API，用于改页面/离线演示）
    --simulate   不打开串口，用合成日志走**同一条解析链路**（无板子自检用）
    --page       页面路径（默认 <脚本目录>/can_lab_page.html）

然后用浏览器打开 http://127.0.0.1:8090/

==================================================================
HTTP 接口
==================================================================
    GET  /                 网页控制台
    GET  /health           健康检查
    GET  /api/state        结构化状态（网页每 500ms 轮询一次）
                           ?log_since=N  只返回 id > N 的日志行（增量，省流量）
    POST /api/cmd          body {"cmd":"s"} → 发一行到串口，返回 {ok:true,...}
    GET  /api/cmd?c=s      同上（方便 curl / 脚本调试）
    POST /api/reset        RTS 脉冲复位板子（尽力而为）+ 清空解析状态
    GET  /api/reset?mode=clear  只清空解析状态，不动板子

串口命令集（网页按钮生成的就是这些，逐字发给固件）：
    s                打印状态（一行 [stat] + 一行 [cfg]）
    t                暂停/恢复周期发送
    b <rate>         改波特率（125000/250000/500000/1000000）
    i <id>           改发送 ID（11 位）
    p <ms>           改发送周期（10..10000）
    m <loop|bus>     切换模式
    f <id> <mask>    改过滤器
    u <n>            突发压力测试
    r                清零统计
    c                清除锁存的故障
    h                帮助

==================================================================
串口日志契约（与固件 esp32_can_lab.ino 的接口，改动要同步这里）
==================================================================
    [boot] esp32_can_lab v1.0.0  chip=ESP32-S3  sdk=v5.5.5
    [cfg] mode=loop rate=500000 id=0x123 period=500 filter_id=0x000 filter_mask=0x7FF
    [tx] seq=123 id=0x123 dlc=8 data=11 22 33 44 55 66 77 88
    [rx] seq=123 id=0x123 dlc=8 data=11 22 33 44 55 66 77 88 lat=42us ok=1
    [stat] tx=10 ok=10 fail=0 rx=10 match=10 mismatch=0 drop=0 | tec=0 rec=0
           state=RUN bus_err=0 q=0/16
    [evt] kind=busoff action=recover count=1
    [evt] kind=latched / cleared
    [burst] n=100 sent=100 ok=100 elapsed_ms=12
    [flt] id=0x123 mask=0x7FF result=accept
    [cmd] echo: <用户输入的命令>
    [help] 一行帮助文本

解析是**宽容**的：未知 tag / 缺字段 / 空行 / 乱码都不抛异常；未知行原样进日志面板。

==================================================================
注意
==================================================================
* 只用于本机实验，无鉴权、明文 HTTP。
* 解析历史在服务器内存里，服务器启动之前的历史看不到。
* `[evt] kind=latched/cleared` 只记录到 fault 徽标，**不**伪造 stats.state ——
  state 只信固件 [stat] 行，避免网页和固件说法不一致。
"""

import argparse
import copy
import json
import os
import re
import socket
import threading
import time
import urllib.parse
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    import serial  # pyserial
    HAVE_SERIAL = True
except ImportError:  # 没装也能跑，只是没有串口
    HAVE_SERIAL = False


# ================================================================ 解析：常量

# 网页突发测试允许的上限，超了就地拒绝（防止一条命令把固件刷死）
ALLOWED_RATES = (125000, 250000, 500000, 1000000)
PERIOD_MIN, PERIOD_MAX = 10, 10000
CAN_ID_MAX = 0x7FF          # 11 位标准帧
BURST_MAX = 100000

CAP_RECENT = 80             # 收发流水保留的成对条数
CAP_EVENTS = 200            # 事件保留条数
CAP_LOGS = 400              # 原始日志行保留条数
CAP_HELP = 24               # [help] 文本保留条数
CAP_LAT = 2000              # 待平均的 lat 采样点上限
SERIES_CAP = 120            # 曲线采样点（500ms 一点 ≈ 60s）
SERIES_WINDOW_S = 60.0

RE_HEAD = re.compile(r"^\s*\[([A-Za-z_]+)\]\s?(.*)$")
# data= 后面是空格分隔的十六进制字节；不能靠通用 k=v 抓（会被空格截断）
RE_DATA = re.compile(r"\bdata=((?:[0-9A-Fa-f]{2})(?:[ \t]+[0-9A-Fa-f]{2})*)\b")
RE_Q = re.compile(r"\bq=(\d+)\s*/\s*(\d+)")
RE_EC = re.compile(r"\bec=(\d+)\s*/\s*(\d+)")
RE_LAT = re.compile(r"\blat=([0-9]+(?:\.[0-9]+)?)\s*(us|ms|s)?\b")
RE_KV = re.compile(r"\b([A-Za-z_][A-Za-z0-9_]*)=(\S+)")
RE_BOOTVER = re.compile(r"(?:esp32_can_lab|f103_can_loopback)[^0-9v]*v?([0-9][0-9A-Za-z._-]*)")

# F103 的启动横幅是裸行（无 [tag]），格式与 ESP32 不同，单独识别。
#   例：CAN1 PA11=CAN_RX PA12=CAN_TX  mode=NORMAL  baud=500000 bit/s
RE_F103_BANNER = re.compile(
    r"\bmode=([A-Za-z_]+)\s+baud=(\d+)", re.IGNORECASE)
#   例：TX: std id=0x101  period=500ms  data[4..7]=A5 5A C3 3C
RE_F103_TXLINE = re.compile(
    r"\bTX:\s*std\s+id=(0x[0-9A-Fa-f]+|\d+)\s+period=(\d+)", re.IGNORECASE)

# F103 的 `can_state` 是 HAL 原始枚举值，映射成与 ESP32 同名的字符串，
# 让网页的"链路健康"面板对两端通用。
# 取值见 stm32f1xx_hal_can.h: HAL_CAN_STATE_*
CAN_HAL_STATE = {
    0: "STOPPED",    # HAL_CAN_STATE_RESET
    1: "STOPPED",    # HAL_CAN_STATE_READY
    2: "RUN",        # HAL_CAN_STATE_BUSY
    3: "RUN",        # HAL_CAN_STATE_BUSY_TX
    4: "RUN",        # HAL_CAN_STATE_BUSY_RX
    5: "RUN",        # HAL_CAN_STATE_BUSY_TX_RX
    6: "BUSOFF",     # HAL_CAN_STATE_ERROR
}

# 网页命令白名单：单字母命令 + 带参数的，逐字匹配后才发给固件
RE_CMD = re.compile(
    r"^(?:"
    r"[strch]"
    r"|b\s+\d{1,7}"
    r"|i\s+(?:0x[0-9A-Fa-f]{1,8}|\d{1,10})"
    r"|p\s+\d{1,5}"
    r"|m\s+(?:loop|bus)"
    r"|f\s+(?:0x[0-9A-Fa-f]{1,8}|\d{1,10})\s+(?:0x[0-9A-Fa-f]{1,8}|\d{1,10})"
    r"|u\s+\d{1,6}"
    r")$")


# ================================================================ 解析：小工具

def _num(text, default=None):
    """宽容取整数：0x 前缀按十六进制，否则十进制；取不到返回 default。"""
    if text is None:
        return default
    s = str(text).strip()
    if not s:
        return default
    try:
        neg = s.startswith("-")
        body = s[1:] if neg else s
        if body[:2].lower() == "0x":
            v = int(body, 16)
        elif re.fullmatch(r"[0-9]+", body):
            v = int(body, 10)
        else:
            # 故意不把 "abc" 之类当十六进制：那会把 ok=abc 解析成 2748，
            # 数值字段宁可判为"缺失"并保留旧值，也不能悄悄变出假数据。
            return default
        return -v if neg else v
    except (ValueError, TypeError):
        return default


def _can_id(text):
    """CAN ID：0x123 / 0X123 / 123 / 0x7FF；超出 11 位也照存（页面上标红）。"""
    v = _num(text, None)
    if v is None or v < 0:
        return None
    return v


def _hex(v, width=0):
    if v is None:
        return None
    return "0x%0*X" % (width, v) if width else "0x%X" % v


def _is_ext_frame(raw):
    """
    把两端的 `ide=` 统一成 0/1。

    ⚠ 两端语义不同，不能直接比较：
      - ESP32 打的是 `f.ext`，0 = 标准帧，1 = 扩展帧
      - F103 打的是 STM32 HAL 常量 `CAN_ID_STD=0x00000000` / `CAN_ID_EXT=0x00000004`，
        所以扩展帧是 **4**
    见 `stm32f1xx_hal_can.h:435-436`。

    这里按真实 CAN ID 上限区分（标准帧 ≤ 0x7FF），比猜常量更稳：
    只要不是 0 且不是 1，就按 HAL 的 4 解释。
    """
    v = _num(raw)
    if v is None:
        return 0
    if v in (0, 1):
        return int(v)
    # F103 的 CAN_ID_EXT = 4；其它非零 HAL 常量也按"扩展"处理
    return 1 if v else 0


def _kv(body):
    """把 `k=v k=v` 扫成 dict；重复键取最后一个。`|` 当分隔符。"""
    out = {}
    if not body:
        return out
    for m in RE_KV.finditer(body.replace("|", " ")):
        out[m.group(1).lower()] = m.group(2)
    return out


def _data_bytes(body):
    """data=11 22 … → [0x11, 0x22, …]；不合法返回 None。"""
    m = RE_DATA.search(body or "")
    if not m:
        return None
    try:
        return [int(x, 16) for x in m.group(1).split()]
    except ValueError:
        return None


def _lat_us(body):
    """lat=42us / lat=1.5ms / lat=42 → 微秒整数；拿不到返回 None。"""
    m = RE_LAT.search(body or "")
    if not m:
        return None
    try:
        v = float(m.group(1))
    except ValueError:
        return None
    unit = (m.group(2) or "us").lower()
    if unit == "ms":
        v *= 1000.0
    elif unit == "s":
        v *= 1000000.0
    return int(round(v))


def _stamp(ts):
    return ts if ts is not None else time.strftime("%H:%M:%S")


def _state_caps(state):
    c = state.get("_caps") or {}
    return (c.get("recent", CAP_RECENT), c.get("events", CAP_EVENTS),
            c.get("logs", CAP_LOGS), c.get("help", CAP_HELP))


def _next_id(state, key):
    seqs = state.setdefault("_seq", {})
    seqs[key] = seqs.get(key, 0) + 1
    return seqs[key]


def _log(state, ts, text, kind):
    """原始日志面板：每行都留，未知行也在（契约要求原样显示）。"""
    cap_logs = _state_caps(state)[2]
    logs = state.setdefault("logs", [])
    logs.append({"id": _next_id(state, "log"), "t": _stamp(ts),
                 "text": text, "kind": kind})
    if len(logs) > cap_logs:
        del logs[:len(logs) - cap_logs]
    return logs[-1]


def _event(state, ts, kind, text, level="info"):
    cap_events = _state_caps(state)[1]
    events = state.setdefault("events", [])
    events.append({"id": _next_id(state, "event"), "t": _stamp(ts),
                   "kind": kind, "text": text, "level": level})
    if len(events) > cap_events:
        del events[:len(events) - cap_events]
    return events[-1]


def _reset_counters(state):
    """收到 [boot] 说明板子重启了：计数与流水清零，事件/日志保留（有历史价值）。"""
    st = state.setdefault("stats", {})
    for k in ("tx", "ok", "fail", "rx", "match", "peer", "mismatch", "drop",
              "tec", "rec", "bus_err",
              "skip", "other", "hwerr", "err", "bof", "rcv",
              "latched", "can_state", "sup", "busoff"):
        st[k] = 0
    st["state"] = "STOPPED"
    st["q"] = 0
    state["recent"] = []
    state["_rx_lat"] = []
    state["_rx_lines"] = 0
    state["fault"] = {"latched": False, "busoff": 0, "last": None, "last_t": None}
    state["burst"] = None
    state["flt"] = None


# ================================================================ 解析：初始状态

def new_state(cap_recent=CAP_RECENT, cap_events=CAP_EVENTS,
              cap_logs=CAP_LOGS, cap_help=CAP_HELP):
    """一份空的解析状态。测试与服务器都从它开始。"""
    return {
        "dev": {
            "mode": None, "rate": None, "id": None, "period": None,
            "filter_id": None, "filter_mask": None,
            "version": None, "chip": None, "sdk": None,
            "fw_name": None,
        },
        "stats": {
            "tx": 0, "ok": 0, "fail": 0, "rx": 0, "match": 0, "peer": 0,
            "mismatch": 0, "drop": 0, "tec": 0, "rec": 0,
            "state": None, "bus_err": 0, "q": 0, "q_cap": 0,
        },
        "fault": {"latched": False, "busoff": 0, "last": None, "last_t": None},
        "burst": None,
        "flt": None,
        "help": [],
        "recent": [],
        "events": [],
        "logs": [],
        "_rx_lat": [],
        "_rx_lines": 0,
        "_caps": {"recent": cap_recent, "events": cap_events,
                  "logs": cap_logs, "help": cap_help},
        "_seq": {"log": 0, "event": 0},
    }


# ================================================================ 解析：主函数

def _pair_open(state, seq, direction):
    """
    找一个同 seq、且**本方向还没填**的流水记录。

    direction="tx" 时只认 t_tx 为空的（rx 先到的情况），"rx" 时只认 t_rx 为空的。
    这样 `[rx]` 先于 `[tx]` 打印（服务器从中间开始抓）也能合成一条，不会出现
    两条各缺一半的孤儿行；seq 回绕时从新往旧找，最多错配到同 seq 的旧帧。
    """
    if seq is None:
        return None
    key = "t_tx" if direction == "tx" else "t_rx"
    for p in reversed(state["recent"]):
        if p.get("seq") == seq and p.get(key) is None:
            return p
    return None


def _pair_new(state, ts):
    p = {
        "id": None, "idHex": None, "dlc": None,
        "seq": None,
        "dataTx": None, "dataRx": None,
        "lat_us": None, "ok": None,
        "t_tx": None, "t_rx": None,
    }
    state["recent"].append(p)
    cap_recent = _state_caps(state)[0]
    if len(state["recent"]) > cap_recent:
        del state["recent"][:len(state["recent"]) - cap_recent]
    return p


def parse_line(state, line, ts=None):
    """
    把一行串口输出解析进 state，并返回一条描述记录（便于日志染色/测试断言）。

    纯函数性质：只改 state、只看入参（ts 不传就用当前时钟），任何输入都不抛异常。
    返回 {"kind": ..., "line": ...} 形状，kind 取值：
        boot cfg tx rx stat evt burst flt cmd help raw blank
    其中 raw = 不在契约里的行（原样进日志），blank = 空行。
    """
    raw_line = line if isinstance(line, str) else str(line)
    s = raw_line.replace("\x00", "").strip()
    rec = {"kind": "blank", "line": raw_line}

    if not s:
        return rec

    m = RE_HEAD.match(s)
    if not m:
        # 没 [tag] 的行：可能是启动横幅、噪声、半截行 —— 原样进日志，不算错。
        #
        # 但 F103 的启动横幅是**裸行**（没有 [tag] 前缀），格式与 ESP32 不同：
        #   CAN1 PA11=CAN_RX PA12=CAN_TX  mode=NORMAL  baud=500000 bit/s
        #   TX: std id=0x101  period=500ms  data[4..7]=A5 5A C3 3C
        # 这里顺手把它解析进 dev，否则双节点看板里 F103 的模式/波特率/ID 永远是空。
        bm = RE_F103_BANNER.search(s)
        if bm:
            dev = state["dev"]
            dev["fw_name"] = "f103_can_loopback"
            dev["mode"] = (bm.group(1) or "").lower()
            dev["rate"] = _num(bm.group(2))
            state["boot_t"] = _stamp(ts)
            _reset_counters(state)
            _log(state, ts, s, "boot")
            _event(state, ts, "boot",
                   "F103 启动 mode=%s baud=%s" % (dev["mode"], dev["rate"]), "ok")
            rec["kind"] = "boot"
            rec["tag"] = "boot"
            return rec
        tm = RE_F103_TXLINE.search(s)
        if tm:
            dev = state["dev"]
            dev["tx_id"] = _can_id(tm.group(1))
            dev["id"] = dev["tx_id"]
            dev["period"] = _num(tm.group(2))
            _log(state, ts, s, "cfg")
            rec["kind"] = "cfg"
            rec["tag"] = "cfg"
            return rec
        _log(state, ts, s, "raw")
        rec["kind"] = "raw"
        rec["tag"] = None
        return rec

    tag = m.group(1).lower()
    body = m.group(2) or ""
    kv = _kv(body)
    rec["tag"] = tag
    dev = state["dev"]
    st = state["stats"]

    # ---------------- [boot] 启动横幅 ----------------
    if tag == "boot":
        vm = RE_BOOTVER.search(body)
        dev["fw_name"] = "esp32_can_lab"
        dev["version"] = vm.group(1) if vm else kv.get("ver")
        dev["chip"] = kv.get("chip")
        dev["sdk"] = kv.get("sdk")
        state["boot_t"] = _stamp(ts)
        _reset_counters(state)
        _log(state, ts, s, "boot")
        _event(state, ts, "boot",
               "设备启动 %s chip=%s sdk=%s" % (dev["version"] or "?",
                                               dev["chip"] or "?",
                                               dev["sdk"] or "?"), "ok")
        rec.update({"kind": "boot", "version": dev["version"],
                    "chip": dev["chip"], "sdk": dev["sdk"]})
        return rec

    # ---------------- [cfg] 当前配置 ----------------
    if tag == "cfg":
        if "mode" in kv:
            dev["mode"] = kv["mode"].lower()
        if "rate" in kv:
            dev["rate"] = _num(kv.get("rate"))
        if "id" in kv:
            dev["id"] = _can_id(kv.get("id"))
        if "period" in kv:
            dev["period"] = _num(kv.get("period"))
        if "filter_id" in kv:
            dev["filter_id"] = _can_id(kv.get("filter_id"))
        if "filter_mask" in kv:
            dev["filter_mask"] = _can_id(kv.get("filter_mask"))
        _log(state, ts, s, "cfg")
        rec.update({"kind": "cfg", "dev": copy.deepcopy(dev)})
        return rec

    # ---------------- [tx] 发一帧 ----------------
    if tag == "tx":
        seq = _num(kv.get("seq"))
        cid = _can_id(kv.get("id"))
        dlc = _num(kv.get("dlc"))
        data = _data_bytes(body)
        ext = _is_ext_frame(kv.get("ide"))
        p = _pair_open(state, seq, "tx")
        if p is None:
            p = _pair_new(state, ts)
        p["seq"] = seq
        p["id"] = cid if cid is not None else p["id"]
        p["idHex"] = _hex(p["id"], 3)
        p["dlc"] = dlc if dlc is not None else p["dlc"]
        p["dataTx"] = data
        p["ext"] = ext
        p["t_tx"] = _stamp(ts)
        _log(state, ts, s, "tx")
        rec.update({"kind": "tx", "seq": seq, "id": cid,
                    "idHex": _hex(cid, 3), "dlc": dlc, "data": data,
                    "ext": ext})
        return rec

    # ---------------- [rx] 收一帧 ----------------
    if tag == "rx":
        seq = _num(kv.get("seq"))
        cid = _can_id(kv.get("id"))
        dlc = _num(kv.get("dlc"))
        data = _data_bytes(body)
        lat = _lat_us(body)
        ok = _num(kv.get("ok"))
        ext = _is_ext_frame(kv.get("ide"))
        # peer=1 表示这是对端（F103）的心跳帧，不是本机回声。真实总线下本机收不到
        # 自己的帧，所以 ok 恒为 0 —— 这类帧**不能**算成校验失败，否则每收到一帧
        # 对端心跳就刷一条假的 mismatch 告警（实测 peer 一直在涨，告警面板会被刷屏）。
        is_peer = _num(kv.get("peer")) == 1
        p = _pair_open(state, seq, "rx")
        if p is None:
            p = _pair_new(state, ts)
        p["seq"] = seq
        p["id"] = cid if cid is not None else p["id"]
        p["idHex"] = _hex(p["id"], 3)
        p["dlc"] = dlc if dlc is not None else p["dlc"]
        p["ext"] = ext
        p["dataRx"] = data
        p["lat_us"] = lat
        p["ok"] = ok
        p["peer"] = 1 if is_peer else 0
        p["t_rx"] = _stamp(ts)
        # 逐行计数（不是 stats.rx）：[stat] 是周期性打印的，用它的差分算帧率
        # 会让曲线在 0 和真实值之间跳；每收到一行 [rx] 就 +1 才平滑。
        state["_rx_lines"] = (state.get("_rx_lines") or 0) + 1
        if lat is not None:
            state.setdefault("_rx_lat", []).append(lat)
            if len(state["_rx_lat"]) > CAP_LAT:
                del state["_rx_lat"][:len(state["_rx_lat"]) - CAP_LAT]
        # ok 缺失时是"未知"（None），不能当失败；只有明确 ok=0 且又不是 peer 帧，
        # 才算真正的校验失败。
        failed = (ok is not None and ok == 0)
        _log(state, ts, s, "rxbad" if (failed and not is_peer) else "rx")
        if failed and not is_peer:
            _event(state, ts, "mismatch", "第 %s 帧内容校验失败（ok=0）" % (seq,),
                   "bad")
        rec.update({"kind": "rx", "seq": seq, "id": cid, "idHex": _hex(cid, 3),
                    "dlc": dlc, "data": data, "lat_us": lat, "ok": ok,
                    "ext": ext, "peer": 1 if is_peer else 0})
        return rec

    # ---------------- [stat] 统计 + 链路健康 ----------------
    if tag == "stat":
        # 字段名取两端的并集：ESP32 与 F103 的 stat 行不完全一样，
        # 这里按"有就取、没有就跳过"处理，同一套解析器服务两端。
        #   ESP32: tx ok fail rx match peer mismatch drop | tec rec state bus_err q=n/32
        #   F103 : tx ok fail skip | rx match peer other mismatch drop hwerr |
        #          err bof rcv latched | ec=tec/rec | can_state=2 sup=0
        num_fields = ("tx", "ok", "fail", "rx", "match", "peer", "mismatch",
                      "drop", "tec", "rec", "bus_err",
                      # ---- F103 特有 ----
                      "skip", "other", "hwerr", "err", "bof", "rcv",
                      "latched", "can_state", "sup", "busoff",
                      # ---- 通信超时监视（两端都有，2026-11-05 新增）----
                      # to     累计超时次数（边沿计数，0→1 才 +1）
                      # to_ms  最近一次超时时长(ms)
                      # to_max 历史最长超时(ms)
                      # to_now 当前这轮已持续(ms)；未超时为 0
                      # 不解析这四项的话，固件明明输出了、网页上却是空白。
                      "to", "to_ms", "to_max", "to_now")
        got = {}
        for k in num_fields:
            if k in kv:
                v = _num(kv.get(k))
                if v is not None:
                    st[k] = v
                    got[k] = v
        if "state" in kv:
            st["state"] = kv["state"].upper()
            got["state"] = st["state"]
        # F103 把错误计数器合写成 `ec=tec/rec`，拆成 tec/rec 两个标准字段，
        # 这样网页的"链路健康"面板对两端通用，不必各写一套。
        me = RE_EC.search(body)
        if me:
            st["tec"] = _num(me.group(1), 0)
            st["rec"] = _num(me.group(2), 0)
            got["tec"], got["rec"] = st["tec"], st["rec"]
        mq = RE_Q.search(body)
        if mq:
            st["q"] = _num(mq.group(1), 0)
            st["q_cap"] = _num(mq.group(2), 0)
            got["q"], got["q_cap"] = st["q"], st["q_cap"]
        # F103 用 latched=0/1 表达故障锁存，ESP32 用 [evt] kind=latched 事件。
        # 统一归到 fault.latched，网页只看这一个标志。
        if "latched" in kv:
            lv = _num(kv.get("latched"))
            if lv is not None:
                state.setdefault("fault", {})["latched"] = bool(lv)
                got["latched"] = lv
        # F103 的 can_state 是 HAL 原始状态码，映射成与 ESP32 同名的 state 字符串，
        # 否则同一块面板在两端显示不同语义。
        if "can_state" in kv:
            cs = _num(kv.get("can_state"))
            if cs is not None:
                name = CAN_HAL_STATE.get(cs)
                if name:
                    st["state"] = name
                    got["state"] = name
        _log(state, ts, s, "stat")
        rec.update({"kind": "stat", "fields": got,
                    "stats": copy.deepcopy(st)})
        return rec

    # ---------------- [evt] 故障事件 ----------------
    if tag == "evt":
        kind = (kv.get("kind") or "").lower()
        action = (kv.get("action") or "").lower()
        count = _num(kv.get("count"))
        fault = state.setdefault("fault", {})
        level = "info"
        if kind == "busoff":
            fault["busoff"] = (fault.get("busoff") or 0) + (count or 1)
            level = "bad"
            text = "BUS-OFF" + ((" → " + action) if action else "") + \
                   ((" ×%d" % count) if count is not None else "")
        elif kind == "latched":
            fault["latched"] = True
            fault["last"] = "latched"
            fault["last_t"] = _stamp(ts)
            level = "bad"
            text = "故障已锁存（需按「清故障」发 c）"
        elif kind == "cleared":
            fault["latched"] = False
            fault["last"] = "cleared"
            fault["last_t"] = _stamp(ts)
            level = "ok"
            text = "锁存故障已清除"
        else:
            text = "事件 " + (kind or "?") + \
                   ((" " + action) if action else "") + \
                   ((" ×%d" % count) if count is not None else "")
        _log(state, ts, s, "evt" if level != "bad" else "evtbad")
        _event(state, ts, kind or "evt", text, level)
        rec.update({"kind": "evt", "evt": kind, "action": action,
                    "count": count, "level": level})
        return rec

    # ---------------- [burst] 突发结果 ----------------
    if tag == "burst":
        n = _num(kv.get("n"))
        sent = _num(kv.get("sent"))
        ok = _num(kv.get("ok"))
        ms = _num(kv.get("elapsed_ms"))
        fps = None
        if sent is not None and ms:
            fps = round(sent * 1000.0 / ms, 1)
        state["burst"] = {"n": n, "sent": sent, "ok": ok,
                          "elapsed_ms": ms, "fps": fps}
        lost = (sent or 0) - (ok or 0)
        text = "突发 n=%s 发 %s / 成功 %s 用时 %sms" % (n, sent, ok, ms)
        if fps is not None:
            text += "（%.1f 帧/秒）" % fps
        if lost > 0:
            text += "，丢 %d" % lost
        _log(state, ts, s, "burst")
        _event(state, ts, "burst", text, "bad" if lost > 0 else "ok")
        rec.update({"kind": "burst", "burst": copy.deepcopy(state["burst"])})
        return rec

    # ---------------- [flt] 过滤器判定 ----------------
    if tag == "flt":
        fid = _can_id(kv.get("id"))
        mask = _can_id(kv.get("mask"))
        result = (kv.get("result") or "").lower() or None
        state["flt"] = {"id": fid, "mask": mask, "result": result}
        _log(state, ts, s, "flt")
        _event(state, ts, "flt",
               "过滤判定 id=%s mask=%s → %s" % (_hex(fid, 3) or "?",
                                               _hex(mask, 3) or "?",
                                               result or "?"),
               "ok" if result == "accept" else "info")
        rec.update({"kind": "flt", "id": fid, "mask": mask, "result": result})
        return rec

    # ---------------- [cmd] 设备回显 ----------------
    if tag == "cmd":
        text = re.sub(r"^\s*echo\s*:\s*", "", body, flags=re.I)
        _log(state, ts, s, "cmd")
        rec.update({"kind": "cmd", "text": text})
        return rec

    # ---------------- [help] 帮助文本 ----------------
    if tag == "help":
        cap_help = _state_caps(state)[3]
        text = body.strip()
        state["help"].append(text)
        if len(state["help"]) > cap_help:
            del state["help"][:len(state["help"]) - cap_help]
        _log(state, ts, s, "help")
        rec.update({"kind": "help", "text": text})
        return rec

    # ---------------- 未知 tag：忽略，原样显示 ----------------
    _log(state, ts, s, "unknown")
    rec["kind"] = "raw"
    return rec


def parse_text(state, text, ts=None):
    """把一段多行文本顺序喂给 parse_line，返回记录列表（工具/测试用）。"""
    out = []
    for line in (text or "").splitlines():
        out.append(parse_line(state, line, ts))
    return out


# ================================================================ 命令校验

def validate_cmd(cmd):
    """
    返回 (规范化后的命令, 错误文案或 None)。宁可在这里拒绝，也不要发一条
    会让固件状态异常的串口命令。
    """
    if not isinstance(cmd, str):
        return None, "命令必须是字符串"
    c = re.sub(r"\s+", " ", cmd.strip())
    if not c:
        return None, "命令为空"
    if len(c) > 48:
        return None, "命令过长"
    if not RE_CMD.match(c):
        return None, "命令不在允许集内（s t r c h / b i p m f u 带参数）"

    parts = c.split(" ")
    head = parts[0]
    if head == "b":
        rate = _num(parts[1])
        if rate not in ALLOWED_RATES:
            return None, "波特率只允许 " + "/".join(str(r) for r in ALLOWED_RATES)
    elif head == "i":
        cid = _can_id(parts[1])
        if cid is None or not (0 <= cid <= CAN_ID_MAX):
            return None, "发送 ID 必须在 0..0x7FF"
    elif head == "f":
        fid, mask = _can_id(parts[1]), _can_id(parts[2])
        if fid is None or mask is None:
            return None, "过滤器参数不合法"
        if not (0 <= fid <= CAN_ID_MAX) or not (0 <= mask <= CAN_ID_MAX):
            return None, "过滤器 id/mask 必须在 0..0x7FF"
    elif head == "p":
        ms = _num(parts[1])
        if ms is None or not (PERIOD_MIN <= ms <= PERIOD_MAX):
            return None, "周期必须在 %d..%d ms" % (PERIOD_MIN, PERIOD_MAX)
    elif head == "u":
        n = _num(parts[1])
        if n is None or not (1 <= n <= BURST_MAX):
            return None, "突发帧数必须在 1..%d" % BURST_MAX
    return c, None


# ================================================================ 串口桥接

class SerialBridge:
    """
    后台线程独占串口。收到完整行就交给 parse_line，半截行留在缓冲里等后续字节。

    为什么按行：固件一条日志一行，跨行的 `data=` 会让解析错位。
    为什么 DTR/RTS 置无效：某些板子把它们接去 EN/IO0，电平不对会把芯片按在复位。
    """

    def __init__(self, port, baud=115200, enabled=True, on_line=None,
                 on_status=None):
        self.port = port
        self.baud = baud
        self.enabled = bool(enabled and port)
        self.lock = threading.Lock()
        self.ser = None
        self.status = "未启用"
        self.error = None
        self.ok = False
        self._stop = False
        self._buf = bytearray()
        self._on_line = on_line
        self._on_status = on_status
        self.total_bytes = 0
        self.total_lines = 0
        self.opened_at = None

        if not self.enabled:
            self.status = "未启用"
            self.error = "--no-serial：未打开串口"
            return
        if not HAVE_SERIAL:
            self.status = "不可用"
            self.error = "未安装 pyserial（pip install pyserial）"
            return
        self.status = "正在打开…"
        self.error = None
        threading.Thread(target=self._run, daemon=True).start()

    # ---------- 状态回调 ----------
    def _set(self, status, error):
        self.status = status
        self.error = error
        if self._on_status:
            try:
                self._on_status(status, error)
            except Exception:
                pass

    # ---------- 后台读线程 ----------
    def _run(self):
        while not self._stop:
            try:
                ser = serial.Serial(self.port, self.baud, timeout=0.05,
                                    dsrdtr=False, rtscts=False, xonxoff=False)
                try:
                    ser.dtr = False
                    ser.rts = False
                except Exception:
                    pass
                with self.lock:
                    self.ser = ser
                self.ok = True
                self.opened_at = time.time()
                self._buf.clear()
                self._set("已连接 %s @ %d" % (self.port, self.baud), None)
                while not self._stop:
                    n = ser.in_waiting
                    if n:
                        data = ser.read(n)
                        if data:
                            self._feed(data)
                    else:
                        time.sleep(0.03)
            except Exception as e:
                self.ok = False
                self._set("打开失败: %s" % (e,), str(e))
                with self.lock:
                    self.ser = None
                time.sleep(3)   # 可能被 IDE 占着，3 秒后重试（契约要求）

    def _feed(self, data):
        self._buf += data
        self.total_bytes += len(data)
        cap = 64 * 1024
        if len(self._buf) > cap:            # 长期没有换行（乱码流）时别无限涨
            cut = len(self._buf) - cap
            del self._buf[:cut]
        while True:
            idx = self._buf.find(b"\n")
            if idx < 0:
                break
            chunk = bytes(self._buf[:idx])
            del self._buf[:idx + 1]
            self.total_lines += 1
            text = chunk.decode("utf-8", "replace").rstrip("\r")
            if self._on_line:
                try:
                    self._on_line(text)
                except Exception:
                    pass

    # ---------- 供 HTTP 线程调用 ----------
    def send(self, text) -> bool:
        with self.lock:
            ser = self.ser
        if not ser:
            return False
        try:
            ser.write((text + "\n").encode("utf-8"))
            ser.flush()
            return True
        except Exception as e:
            self.ok = False
            self._set("写入失败: %s" % (e,), str(e))
            return False

    def pulse_reset(self):
        """RTS 脉冲复位板子（尽力而为，取决于板子把 RTS 接到了 EN 与否）。"""
        with self.lock:
            ser = self.ser
        if not ser:
            return False, "串口未打开"
        try:
            ser.dtr = False       # 保持 IO0 高，进正常启动而不是下载模式
            ser.rts = True        # EN 拉低
            time.sleep(0.12)
            ser.rts = False       # 释放 → 复位
            return True, None
        except Exception as e:
            return False, str(e)

    def info(self):
        return {
            "ok": bool(self.ok and self.enabled),
            "enabled": self.enabled,
            "port": self.port,
            "baud": self.baud,
            "status": self.status,
            "error": None if self.ok else self.error,
            "bytes": self.total_bytes,
            "lines": self.total_lines,
            "uptime_s": (round(time.time() - self.opened_at, 1)
                         if self.opened_at and self.ok else None),
        }


# ================================================================ 全局状态

class State:
    """所有解析结果 + 曲线采样，一把锁保护；HTTP 线程只读快照。"""

    lock = threading.Lock()
    state = new_state()
    bridge = None
    started_at = time.time()

    series = {"rate": deque(maxlen=SERIES_CAP), "lat": deque(maxlen=SERIES_CAP)}
    _last_t = None
    _last_rx = 0
    _sample_dt = 0.4          # 采样最小间隔（秒），避免刷新频率影响曲线

    @classmethod
    def ingest(cls, line):
        with cls.lock:
            rec = parse_line(cls.state, line)
        return rec

    @classmethod
    def clear_device(cls):
        """清空解析出来的设备状态；events/logs 保留（新事件会说明为什么空了）。"""
        with cls.lock:
            fresh = new_state()
            for k in ("events", "logs", "help", "_seq"):
                fresh[k] = cls.state.get(k, fresh[k])
            fresh["_seq"] = dict(cls.state.get("_seq", {}))
            cls.state = fresh
            cls.series["rate"].clear()
            cls.series["lat"].clear()
            cls._last_t = None
            cls._last_rx = 0
            _event(cls.state, None, "clear", "解析状态已清空（等待设备重新打印）")

    @classmethod
    def sample(cls):
        """每次 /api/state 调一次：算 rx 帧率与平均回环延迟，攒 60 秒曲线。"""
        now = time.time()
        with cls.lock:
            # 用逐行 [rx] 计数算帧率（见 parse_line 里的说明），比 stats.rx 平滑
            rx = cls.state.get("_rx_lines") or 0
            if cls._last_t is None:
                cls._last_t = now
                cls._last_rx = rx
                cls.state["_rx_lat"] = []
                return
            dt = now - cls._last_t
            if dt < cls._sample_dt:
                return
            drx = rx - cls._last_rx
            if drx < 0:            # 板子重启，计数归零
                drx = 0
            rate = drx / dt if dt > 0 else 0.0
            lats = cls.state.get("_rx_lat") or []
            cls.state["_rx_lat"] = []
            lat = round(sum(lats) / len(lats), 1) if lats else None
            cls._last_t = now
            cls._last_rx = rx
            cls.series["rate"].append([round(now, 3), round(rate, 1)])
            cls.series["lat"].append([round(now, 3), lat])

    @classmethod
    def snapshot(cls, log_since=None):
        with cls.lock:
            st = copy.deepcopy(cls.state)
            series = {
                "rate": list(cls.series["rate"]),
                "lat": list(cls.series["lat"]),
                "window_s": SERIES_WINDOW_S,
            }
        logs = st.get("logs", [])
        if log_since is not None:
            logs = [x for x in logs if x["id"] > log_since]
        log_seq = st["logs"][-1]["id"] if st.get("logs") else 0
        events = st.get("events", [])[-5:]
        return {
            "dev": st["dev"],
            "stats": st["stats"],
            "fault": st.get("fault") or {},
            "burst": st.get("burst"),
            "flt": st.get("flt"),
            "help": st.get("help", []),
            "recent": st.get("recent", []),
            "events": events,
            "logs": logs,
            "log_seq": log_seq,
            "event_seq": (st.get("events") or [{}])[-1].get("id", 0)
                         if st.get("events") else 0,
            "series": series,
            "boot_t": st.get("boot_t"),
        }


# ================================================================ 页面加载

PAGE_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                         "can_lab_page.html")
_page_cache = {"mtime": None, "text": ""}


def load_page():
    """按 mtime 缓存；改完 HTML 刷新浏览器即生效，无需重启服务器。"""
    try:
        stt = os.stat(PAGE_PATH)
        if _page_cache["mtime"] != stt.st_mtime_ns:
            with open(PAGE_PATH, "r", encoding="utf-8") as f:
                _page_cache["text"] = f.read()
            _page_cache["mtime"] = stt.st_mtime_ns
        return _page_cache["text"]
    except OSError as e:
        return ("<html><body style='background:#111;color:#eee;font:14px sans-serif'>"
                "<h1>can_lab_page.html 缺失</h1><p>" + str(e) + "</p></body></html>")


# ================================================================ HTTP

class Handler(BaseHTTPRequestHandler):
    server_version = "can-lab/1.0"
    protocol_version = "HTTP/1.1"

    def _say(self, msg):
        try:
            print(msg, flush=True)
        except (BrokenPipeError, OSError, ValueError):
            pass

    def log_message(self, fmt, *args):
        pass  # 访问日志太吵；有价值的信息都在页面上

    # ---- 路由 ----
    def do_GET(self):
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path
        qs = urllib.parse.parse_qs(parsed.query)

        if path == "/":
            return self._send_text(200, load_page(), "text/html; charset=utf-8")
        if path == "/favicon.ico":
            self.send_response(204)
            self.send_header("Content-Length", "0")
            self.end_headers()
            return
        if path == "/health":
            return self._send_text(200, "ok")
        if path == "/api/state":
            return self._api_state(qs)
        if path == "/api/cmd":
            return self._api_cmd(qs.get("c", [""])[0])
        if path == "/api/reset":
            return self._api_reset(qs.get("mode", ["pulse"])[0])
        return self._send_text(404, "404 Not Found")

    def do_POST(self):
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path
        body = self._read_body()
        if path == "/api/cmd":
            cmd = ""
            if isinstance(body, dict):
                cmd = body.get("cmd", "") or body.get("c", "")
            return self._api_cmd(cmd)
        if path == "/api/reset":
            mode = (body or {}).get("mode", "pulse") if isinstance(body, dict) else "pulse"
            return self._api_reset(mode)
        return self._send_text(404, "404 Not Found")

    def _read_body(self):
        try:
            n = int(self.headers.get("Content-Length") or 0)
        except (TypeError, ValueError):
            n = 0
        if n <= 0:
            return {}
        raw = self.rfile.read(min(n, 64 * 1024))
        try:
            return json.loads(raw.decode("utf-8", "replace"))
        except (ValueError, UnicodeDecodeError):
            return {}

    # ---- 输出小工具 ----
    def _send_text(self, code, body, ctype="text/plain; charset=utf-8"):
        raw = body.encode("utf-8") if isinstance(body, str) else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(raw)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _json(self, obj, code=200):
        self._send_text(code, json.dumps(obj, ensure_ascii=False),
                        "application/json; charset=utf-8")

    # ---- API: 状态 ----
    def _api_state(self, qs):
        log_since = None
        if "log_since" in qs:
            try:
                log_since = int(qs["log_since"][0])
            except (ValueError, IndexError):
                log_since = None
        State.sample()
        snap = State.snapshot(log_since)
        bridge = State.bridge
        snap["serial"] = (bridge.info() if bridge else
                          {"ok": False, "enabled": False, "port": None,
                           "baud": None, "status": "未启用",
                           "error": "服务器未创建串口对象"})
        snap["server"] = {
            "version": Handler.server_version,
            "uptime_s": round(time.time() - State.started_at, 1),
            "now": time.strftime("%H:%M:%S"),
        }
        # dev.filter 是契约里写的形状，另外保留扁平字段给曲线/徽标直接用
        dev = snap["dev"]
        dev["filter"] = {"id": dev.get("filter_id"),
                         "mask": dev.get("filter_mask")}
        self._json(snap)

    # ---- API: 发命令 ----
    def _api_cmd(self, cmd):
        norm, err = validate_cmd(cmd)
        if err:
            State.ingest("[cmd] 拒绝: %s（%s）" % (str(cmd)[:40], err))
            return self._json({"ok": False, "error": err, "cmd": cmd}, 400)
        bridge = State.bridge
        ok = bridge.send(norm) if bridge else False
        State.ingest("[cmd] echo: %s" % norm)
        if not ok:
            reason = (bridge.error if bridge else "服务器未创建串口对象") or "串口不可用"
            _event(State.state, None, "cmd",
                   "命令 %s 发送失败（%s）" % (norm, reason), "bad")
            return self._json({"ok": False, "error": reason, "cmd": norm}, 200)
        self._say("[cmd ] -> %s" % norm)
        _event(State.state, None, "cmd", "已发送命令 %s" % norm, "info")
        return self._json({"ok": True, "cmd": norm})

    # ---- API: 复位 / 清状态 ----
    def _api_reset(self, mode):
        mode = (mode or "pulse").lower()
        pulsed, perr = (False, None)
        if mode == "pulse":
            bridge = State.bridge
            pulsed, perr = (bridge.pulse_reset() if bridge else
                            (False, "服务器未创建串口对象"))
        State.clear_device()
        _event(State.state, None, "reset",
               "已清空解析状态" + ("，并发出 RTS 复位脉冲" if pulsed else
                                 ("（复位未执行：%s）" % perr if perr else "")),
               "ok" if pulsed else "info")
        self._say("[cmd ] reset mode=%s pulsed=%s" % (mode, pulsed))
        return self._json({"ok": True, "mode": mode, "pulsed": pulsed,
                          "error": perr})


# ================================================================ 模拟器（无板子自检）

def _simulator_loop(stop_event):
    """
    --simulate 用：造一段符合契约的日志，走**和真串口一样**的解析路径。
    目的是让没有板子时也能验证页面与解析器；不是协议仿真器。
    """
    seq = 0
    tick = 0
    lat = 42
    while not stop_event.is_set():
        tick += 1
        if tick == 1:
            State.ingest("[boot] esp32_can_lab v1.0.0  chip=ESP32-S3  sdk=v5.5.5")
            State.ingest("[cfg] mode=loop rate=500000 id=0x123 period=500 "
                         "filter_id=0x000 filter_mask=0x7FF")
        seq += 1
        lat = 40 + (seq * 7) % 19
        data = " ".join("%02X" % ((seq + i * 3) & 0xFF) for i in range(8))
        State.ingest("[tx] seq=%d id=0x123 dlc=8 data=%s" % (seq, data))
        bad = (seq % 97 == 0)
        State.ingest("[rx] seq=%d id=0x123 dlc=8 data=%s lat=%dus ok=%d"
                     % (seq, data, lat, 0 if bad else 1))
        if tick % 16 == 0:
            rx = seq
            State.ingest("[stat] tx=%d ok=%d fail=0 rx=%d match=%d mismatch=%d "
                         "drop=0 | tec=0 rec=0 state=RUN bus_err=0 q=%d/16"
                         % (rx, rx, rx, rx, 1 if seq >= 97 else 0, rx % 5))
        if tick == 24:
            State.ingest("[burst] n=100 sent=100 ok=100 elapsed_ms=12")
        if tick == 32:
            State.ingest("[flt] id=0x123 mask=0x7FF result=accept")
        if tick == 40:
            State.ingest("[evt] kind=busoff action=recover count=1")
            State.ingest("[stat] tx=%d ok=%d fail=0 rx=%d match=%d mismatch=0 "
                         "drop=0 | tec=0 rec=0 state=BUSOFF bus_err=1 q=0/16"
                         % (seq, seq, seq, seq))
        if tick == 44:
            State.ingest("[evt] kind=latched")
        if tick == 48:
            State.ingest("[evt] kind=cleared")
            State.ingest("[stat] tx=%d ok=%d fail=0 rx=%d match=%d mismatch=0 "
                         "drop=0 | tec=0 rec=0 state=RUN bus_err=0 q=1/16"
                         % (seq, seq, seq, seq))
        if tick == 56:
            State.ingest("[help] s 状态 / t 暂停 / b <rate> / i <id> / p <ms>")
        time.sleep(0.12)


# ================================================================ 主程序

def local_ips():
    ips = set()
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except Exception:
        pass
    return sorted(i for i in ips if not i.startswith("127."))


def main():
    global PAGE_PATH

    ap = argparse.ArgumentParser(
        description="ESP32 CAN 回环试验台：PC 侧可视化控制台（串口 + 网页）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    ap.add_argument("--serial", default="COM4", help="串口（默认 COM4）")
    ap.add_argument("--baud", type=int, default=115200, help="波特率（默认 115200）")
    ap.add_argument("--port", type=int, default=8090, help="网页端口（默认 8090）")
    ap.add_argument("--bind", default="127.0.0.1",
                    help="绑定地址（默认 127.0.0.1；要局域网访问用 0.0.0.0）")
    ap.add_argument("--no-serial", action="store_true", help="不打开串口")
    ap.add_argument("--simulate", action="store_true",
                    help="不打开串口，用合成日志喂解析器（无板子自检）")
    ap.add_argument("--page", default=None,
                    help="页面路径（默认 <脚本目录>/can_lab_page.html）")
    args = ap.parse_args()

    if args.page:
        PAGE_PATH = os.path.abspath(args.page)

    enabled = not (args.no_serial or args.simulate)
    State.bridge = SerialBridge(
        args.serial, args.baud, enabled=enabled,
        on_line=State.ingest,
        on_status=lambda s, e: print("[ser ] %s%s" % (s, ("  (%s)" % e) if e else ""),
                                     flush=True))

    sim_stop = threading.Event()
    if args.simulate:
        threading.Thread(target=_simulator_loop, args=(sim_stop,),
                         daemon=True).start()

    httpd = ThreadingHTTPServer((args.bind, args.port), Handler)
    httpd.daemon_threads = True

    print()
    print("[srv ] 版本     %s" % Handler.server_version)
    print("[srv ] 监听     %s:%d" % (args.bind, args.port))
    print("[srv ] 页面     %s  %s" % (PAGE_PATH,
                                     "(存在)" if os.path.isfile(PAGE_PATH) else "(缺失!)"))
    print("[srv ] 串口     %s" % State.bridge.status)
    if args.simulate:
        print("[srv ] 模拟     已开启（--simulate：日志由本进程合成，不碰硬件）")
    if not HAVE_SERIAL and enabled:
        print("[srv ]   提示: pip install pyserial 才有设备串口")
    print()
    print("[srv ] 控制台:   http://127.0.0.1:%d/" % args.port)
    for ip in ([args.bind] if args.bind not in ("0.0.0.0", "::") else local_ips()):
        print("[srv ] 局域网:   http://%s:%d/" % (ip, args.port))
    print("[srv ] Ctrl+C 退出（退出后才释放串口）")
    print(flush=True)

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n[srv ] 退出")
    finally:
        sim_stop.set()
        httpd.server_close()
        if State.bridge:
            State.bridge._stop = True
        time.sleep(0.05)


if __name__ == "__main__":
    main()
