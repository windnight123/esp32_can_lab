#!/usr/bin/env python3
"""
test_parse_log.py — 对 can_lab_server.parse_line 做离线单元验证

为什么需要：网页上所有数字（计数卡、链路健康卡、吞吐曲线、收发流水）都来自
这一个解析函数。板子不可能每次都正好停在 bus-off / latched 给我抓，所以用
**构造的串口文本**覆盖各分支，保证契约改动能立刻被发现。

覆盖：boot / cfg / tx / rx 正常 / rx 校验失败 / stat 完整 / stat 缺字段 /
      evt busoff / evt latched+cleared / burst / flt / cmd / help /
      未知行 / 空行 / 乱码行 / 乱序 rx / seq 配对 / 计数清零 / 命令校验。

用法：C:\\Python315\\python.exe tests\\test_parse_log.py
退出码：0 全过，1 有失败。
"""

import importlib.util
import os
import sys

sys.dont_write_bytecode = True      # 别在工程里留下 __pycache__

HERE = os.path.dirname(os.path.abspath(__file__))
SRV = os.path.join(HERE, "..", "tools", "can_lab_server.py")
if not os.path.isfile(SRV):
    print("找不到 can_lab_server.py: " + os.path.abspath(SRV))
    sys.exit(2)

spec = importlib.util.spec_from_file_location("can_srv", SRV)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)

parse_line = mod.parse_line
new_state = mod.new_state
parse_text = mod.parse_text
validate_cmd = mod.validate_cmd

PASS = 0
FAIL = 0
FAILED_NAMES = []


def fresh():
    return new_state()


def deep_get(obj, path):
    cur = obj
    for part in path.split("."):
        if isinstance(cur, dict):
            cur = cur.get(part)
        elif isinstance(cur, (list, tuple)):
            try:
                cur = cur[int(part)]     # 支持 negative index 取最新一条
            except (ValueError, IndexError):
                return None
        else:
            return None
    return cur


def check(name, state, line, expect, ts="12:00:00"):
    """解析一行，按 expect 的 'a.b.c' 路径逐条断言。"""
    global PASS, FAIL
    rec = parse_line(state, line, ts)
    bad = []
    for k, want in expect.items():
        cur = deep_get(state, k) if not k.startswith("rec.") else deep_get(rec, k[4:])
        # 允许用浮点近似比较（延迟可能是 1.5ms -> 1500）
        if isinstance(want, float) and isinstance(cur, (int, float)):
            if abs(cur - want) > 1e-6:
                bad.append("%s: 期望 %r 实得 %r" % (k, want, cur))
        elif cur != want:
            bad.append("%s: 期望 %r 实得 %r" % (k, want, cur))
    if bad:
        FAIL += 1
        FAILED_NAMES.append(name)
        print("[FAIL] " + name)
        for b in bad:
            print("       " + b)
    else:
        PASS += 1
        print("[ OK ] " + name)
    return rec


# ================================================================ 1) boot

s = fresh()
check("boot：版本/chip/sdk 解析，计数归零", s,
      "[boot] esp32_can_lab v1.0.0  chip=ESP32-S3  sdk=v5.5.5", {
          "rec.kind": "boot",
          "dev.version": "1.0.0",
          "dev.chip": "ESP32-S3",
          "dev.sdk": "v5.5.5",
          "stats.tx": 0,
          "stats.rx": 0,
          "logs.-1.kind": "boot",
      })

# ================================================================ 2) cfg

s = fresh()
check("cfg：模式/波特率/ID/周期/过滤器全字段", s,
      "[cfg] mode=loop rate=500000 id=0x123 period=500 "
      "filter_id=0x000 filter_mask=0x7FF", {
          "rec.kind": "cfg",
          "dev.mode": "loop",
          "dev.rate": 500000,
          "dev.id": 0x123,
          "dev.period": 500,
          "dev.filter_id": 0x000,
          "dev.filter_mask": 0x7FF,
      })

# cfg 只带了部分字段：其余字段不能被清掉（宽容解析）
parse_line(s, "[cfg] mode=bus rate=250000 id=0x1AB period=100 "
              "filter_id=0x123 filter_mask=0x7FF")
check("cfg：bus 模式 + 只改部分字段时保留旧值", s,
      "[cfg] mode=loop", {
          "dev.mode": "loop",
          "dev.rate": 250000,     # 上一行改的，这行没给就保留
          "dev.id": 0x1AB,
          "dev.filter_id": 0x123,
      })

# ================================================================ 3) tx

s = fresh()
rec = check("tx：seq/id/dlc/data 8 字节", s,
            "[tx] seq=123 id=0x123 dlc=8 data=11 22 33 44 55 66 77 88", {
                "rec.kind": "tx",
                "recent.0.seq": 123,
                "recent.0.id": 0x123,
                "recent.0.idHex": "0x123",
                "recent.0.dlc": 8,
                "recent.0.dataTx.7": 0x88,
                "recent.0.t_tx": "12:00:00",
                "recent.0.t_rx": None,
            })

# ================================================================ 4) rx 正常 + 配对

check("rx：与同 seq 的 tx 配成一对，lat 解析为微秒", s,
      "[rx] seq=123 id=0x123 dlc=8 data=11 22 33 44 55 66 77 88 lat=42us ok=1", {
          "rec.kind": "rx",
          "recent.0.dataRx.0": 0x11,
          "recent.0.lat_us": 42,
          "recent.0.ok": 1,
          "recent.0.t_rx": "12:00:00",
      })

# 不同 seq 的 rx 不能错配到上一条 tx 上
parse_line(s, "[tx] seq=124 id=0x124 dlc=8 data=AA BB CC DD EE FF 00 11")
check("rx：seq 不同则另起一条，不覆盖上一条", s,
      "[rx] seq=125 id=0x125 dlc=8 data=00 00 00 00 00 00 00 00 lat=1.5ms ok=1", {
          "recent.-2.seq": 124,
          "recent.-2.t_rx": None,     # 124 还是孤立的 tx
          "recent.-1.seq": 125,
          "recent.-1.lat_us": 1500,   # 1.5ms 归一化成微秒
          "recent.-1.ok": 1,
      })

# ================================================================ 5) rx 校验失败（ok=0）

s = fresh()
parse_line(s, "[tx] seq=7 id=0x0AA dlc=8 data=01 02 03 04 05 06 07 08")
check("rx 校验失败：ok=0 应高亮并产生 mismatch 事件", s,
      "[rx] seq=7 id=0x0AA dlc=8 data=01 02 03 04 05 06 07 09 lat=55us ok=0", {
          "recent.-1.ok": 0,
          "recent.-1.lat_us": 55,
          "events.-1.kind": "mismatch",
          "events.-1.level": "bad",
          "logs.-1.kind": "rxbad",
      })

# 缺 ok 字段：按"未知"处理，不能当失败也不能崩
s = fresh()
check("rx 缺 ok 字段：不崩，ok 为 None", s,
      "[rx] seq=1 id=0x123 dlc=2 data=11 22 lat=10us", {
          "recent.0.ok": None,
          "recent.0.lat_us": 10,
          "recent.0.dlc": 2,
      })

# ---- 对端（F103）心跳帧：ok=0 是正常语义，绝不能当校验失败 ----
# 真实总线下本机收不到自己的帧，所以收到的都是对端帧，ok 恒为 0。
# 若按 ok==0 判失败，每来一帧对端心跳就刷一条假告警（实测 peer 一直在涨）。
s = fresh()
check("rx peer 帧：ok=0 但 peer=1，不得产生 mismatch 事件", s,
      "[rx] seq=9 id=0x101 dlc=8 data=A0 00 E4 05 A5 5A C3 3C ok=0 peer=1", {
          "recent.0.ok": 0,
          "recent.0.peer": 1,
          "recent.0.idHex": "0x101",
          "events": [],
          "logs.-1.kind": "rx",
      })

# bus 模式下不再打印 lat：缺省必须是 None，且不污染延迟采样
s = fresh()
check("rx 无 lat 字段（bus 模式）：lat_us 为 None，不产生延迟采样", s,
      "[rx] seq=10 id=0x101 dlc=8 data=A1 00 E4 05 A5 5A C3 3C ok=0 peer=1", {
          "recent.0.lat_us": None,
          "recent.0.peer": 1,
          "_rx_lat": [],
      })

# 非 peer 的真失败仍要告警（不能因为改了 peer 逻辑就把真异常放过去）
s = fresh()
parse_line(s, "[tx] seq=11 id=0x102 dlc=8 data=01 02 03 04 05 06 07 08")
check("rx 真失败（非 peer）：ok=0 且无 peer 标志，仍产生 mismatch 事件", s,
      "[rx] seq=11 id=0x7FF dlc=8 data=01 02 03 04 05 06 07 09 ok=0", {
          "recent.-1.ok": 0,
          "recent.-1.peer": 0,
          "events.-1.kind": "mismatch",
          "events.-1.level": "bad",
          "logs.-1.kind": "rxbad",
      })

# 固件在"该帧不可能是本机回声"时打 lat=n/a。解析器必须把它当"无采样"，
# 既不能崩、也不能当成数字 0 拉低平均延迟。
s = fresh()
check("rx lat=n/a：解析为 None，不进延迟采样", s,
      "[rx] seq=12 id=0x101 dlc=8 data=A0 00 E4 05 A5 5A C3 3C lat=n/a ok=0 peer=1", {
          "recent.0.lat_us": None,
          "recent.0.peer": 1,
          "_rx_lat": [],
          "events": [],
      })

# stat 里的 peer 字段要能被解析出来（新版固件才有，旧日志没有也不能崩）
s = fresh()
check("stat 含 peer：解析进 stats.peer", s,
      "[stat] tx=20 ok=20 fail=0 rx=20 match=0 peer=20 mismatch=0 drop=0 | "
      "tec=0 rec=0 state=RUN bus_err=0 q=0/32", {
          "stats.tx": 20,
          "stats.peer": 20,
          "stats.match": 0,
          "stats.mismatch": 0,
          "stats.state": "RUN",
      })

s = fresh()
check("stat 无 peer（旧日志）：不崩，peer 保持 0", s,
      "[stat] tx=5 ok=5 fail=0 rx=5 match=5 mismatch=0 drop=0 | "
      "tec=0 rec=0 state=RUN bus_err=0 q=0/32", {
          "stats.match": 5,
          "stats.peer": 0,
          "stats.mismatch": 0,
      })

# ================================================================ 6) stat 完整

s = fresh()
check("stat 完整：计数 + 链路健康 + 队列深度", s,
      "[stat] tx=10 ok=10 fail=0 rx=10 match=10 mismatch=0 drop=0 | "
      "tec=0 rec=0 state=RUN bus_err=0 q=3/16", {
          "rec.kind": "stat",
          "stats.tx": 10,
          "stats.ok": 10,
          "stats.fail": 0,
          "stats.rx": 10,
          "stats.match": 10,
          "stats.mismatch": 0,
          "stats.drop": 0,
          "stats.tec": 0,
          "stats.rec": 0,
          "stats.state": "RUN",
          "stats.bus_err": 0,
          "stats.q": 3,
          "stats.q_cap": 16,
      })

# bus-off 的 stat：tec/rec 拉满 + state=BUSOFF
check("stat：BUSOFF 状态与 tec/rec 计数", s,
      "[stat] tx=20 ok=18 fail=2 rx=18 match=18 mismatch=0 drop=0 | "
      "tec=255 rec=128 state=BUSOFF bus_err=5 q=0/16", {
          "stats.state": "BUSOFF",
          "stats.tec": 255,
          "stats.rec": 128,
          "stats.bus_err": 5,
          "stats.q": 0,
      })

# ================================================================ 7) stat 缺少字段

s = fresh()
parse_line(s, "[stat] tx=40 ok=39 fail=1 rx=39 match=39 mismatch=0 drop=0 | "
              "tec=3 rec=1 state=RUN bus_err=0 q=7/16")
check("stat 缺字段：只更新出现的字段，其余保留旧值", s,
      "[stat] tx=41 rx=40 state=RUN", {
          "stats.tx": 41,
          "stats.rx": 40,
          "stats.ok": 39,        # 本行没给，保留上一行的
          "stats.tec": 3,
          "stats.q": 7,
          "stats.q_cap": 16,
      })

s = fresh()
check("stat 几乎没有字段：不崩，什么都不改", s,
      "[stat] state=RUN", {
          "rec.kind": "stat",
          "stats.state": "RUN",
          "stats.tx": 0,
          "stats.q_cap": 0,
      })

# 字段值非法（tec=abc）：忽略该字段而不是抛异常
s = fresh()
check("stat 非法数值：忽略该字段，不抛异常", s,
      "[stat] tx=5 ok=abc fail=0 rx=5 state=RUN", {
          "stats.tx": 5,
          "stats.ok": 0,          # abc 解析不出来 -> 保持原值 0
          "stats.rx": 5,
      })

# ================================================================ 8) evt busoff

s = fresh()
check("evt busoff：计数累加 + 红色事件 + 记 recover 动作", s,
      "[evt] kind=busoff action=recover count=1", {
          "rec.kind": "evt",
          "rec.evt": "busoff",
          "fault.busoff": 1,
          "rec.level": "bad",
          "events.-1.kind": "busoff",
          "events.-1.level": "bad",
      })

parse_line(s, "[evt] kind=busoff action=recover count=1")
parse_line(s, "[evt] kind=busoff count=2")
check("evt busoff：多次出现时计数累加（1+1+2+3=7）", s,
      "[evt] kind=busoff action=recover count=3", {
          "fault.busoff": 7,
          "events.-1.level": "bad",
      })

# ================================================================ 9) evt latched / cleared

s = fresh()
parse_line(s, "[stat] tx=10 ok=10 fail=0 rx=10 match=10 mismatch=0 drop=0 | "
              "tec=255 rec=0 state=LATCHED bus_err=1 q=0/16")
check("evt latched：fault.latched 置位，事件红", s,
      "[evt] kind=latched", {
          "rec.kind": "evt",
          "rec.evt": "latched",
          "fault.latched": True,
          "events.-1.level": "bad",
          "stats.state": "LATCHED",   # 来自上面那条 stat，evt 不篡改 state
      })

check("evt cleared：fault.latched 清除，事件转绿", s,
      "[evt] kind=cleared", {
          "fault.latched": False,
          "events.-1.level": "ok",
          "rec.level": "ok",
      })

# 未知 evt kind：不崩，照记
s = fresh()
check("evt 未知 kind：不崩，按普通事件记录", s,
      "[evt] kind=wakeup action=none", {
          "rec.kind": "evt",
          "rec.evt": "wakeup",
          "rec.level": "info",
      })

# ================================================================ 10) burst

s = fresh()
check("burst：n/sent/ok/elapsed + 换算帧率", s,
      "[burst] n=100 sent=100 ok=100 elapsed_ms=12", {
          "rec.kind": "burst",
          "burst.n": 100,
          "burst.sent": 100,
          "burst.ok": 100,
          "burst.elapsed_ms": 12,
          "burst.fps": 8333.3,
          "events.-1.level": "ok",
      })

# 有丢帧时事件应转红
parse_line(s, "[burst] n=100 sent=100 ok=97 elapsed_ms=15")
check("burst 丢帧：ok < sent 时事件标红", s,
      "[burst] n=50 sent=50 ok=50 elapsed_ms=6", {
          "burst.n": 50,
          "burst.fps": 8333.3,
          "events.-1.level": "ok",
      })

# ================================================================ 11) flt

s = fresh()
check("flt：过滤器判定 accept", s,
      "[flt] id=0x123 mask=0x7FF result=accept", {
          "rec.kind": "flt",
          "flt.id": 0x123,
          "flt.mask": 0x7FF,
          "flt.result": "accept",
          "events.-1.level": "ok",
      })

check("flt：result=reject 时事件不算失败但也不算成功", s,
      "[flt] id=0x456 mask=0x7FF result=reject", {
          "flt.result": "reject",
          "events.-1.level": "info",
      })

# ================================================================ 12) cmd / help

s = fresh()
check("cmd echo：文本回显进日志", s,
      "[cmd] echo: b 250000", {
          "rec.kind": "cmd",
          "rec.text": "b 250000",
          "logs.-1.kind": "cmd",
      })

check("help：一行帮助文本被收集", s,
      "[help] s 状态 / t 暂停 / b <rate> 波特率", {
          "rec.kind": "help",
          "help.-1": "s 状态 / t 暂停 / b <rate> 波特率",
      })

# ================================================================ 13) 未知行 / 空行 / 乱码

s = fresh()
check("未知 tag：不进结构化状态，但原样进日志", s,
      "[weird] foo=bar 随便写的", {
          "rec.kind": "raw",
          "logs.-1.kind": "unknown",
          "logs.-1.text": "[weird] foo=bar 随便写的",
          "stats.tx": 0,
      })

check("无 tag 的横幅行：原样进日志", s,
      "ESP-ROM:esp32s3-20210327", {
          "rec.kind": "raw",
          "rec.tag": None,
          "logs.-1.kind": "raw",
      })

check("空行：不算日志，不崩", s, "   ", {
          "rec.kind": "blank",
      })

check("纯乱码行：不崩，原样进日志", s, "\x00\x01\x02 \ufffd\ufffd ???", {
          "rec.kind": "raw",
      })

check("半截行（只有 tag）：不崩，字段全空", s,
      "[cfg]", {
          "rec.kind": "cfg",
          "dev.mode": None,
      })

check("data 不足 8 字节 / 含非法字符：不崩", s,
      "[rx] seq=9 id=0x1 dlc=3 data=AB CD lat=bad ok=1", {
          "rec.kind": "rx",
          "recent.0.dlc": 3,
          "recent.0.dataRx.0": 0xAB,
          "recent.0.dataRx.1": 0xCD,
          "recent.0.lat_us": None,     # lat=bad 解析不出来
          "recent.0.ok": 1,
      })

# ================================================================ 14) 重启清零

s = fresh()
parse_line(s, "[stat] tx=99 ok=99 fail=0 rx=99 match=99 mismatch=0 drop=3 | "
              "tec=7 rec=2 state=BUSOFF bus_err=1 q=12/16")
parse_line(s, "[tx] seq=1 id=0x123 dlc=8 data=00 00 00 00 00 00 00 00")
check("板子重启（新 boot）：计数与流水清零，故障标记复位", s,
      "[boot] esp32_can_lab v1.0.0  chip=ESP32-S3  sdk=v5.5.5", {
          "stats.tx": 0,
          "stats.rx": 0,
          "stats.drop": 0,
          "stats.state": "STOPPED",
          "stats.q": 0,
          "recent": [],
          "fault.latched": False,
          "fault.busoff": 0,
      })

# ================================================================ 15) 时序：乱序 rx 先到

s = fresh()
parse_line(s, "[rx] seq=200 id=0x200 dlc=8 data=00 11 22 33 44 55 66 77 lat=40us ok=1",
           "12:00:00")
check("rx 先到（tx 还没打印）：仍然另起一条，后来 tx 补上同一对", s,
      "[tx] seq=200 id=0x200 dlc=8 data=00 11 22 33 44 55 66 77", {
          "recent.-1.seq": 200,
          "recent.-1.dataTx.0": 0x00,
          "recent.-1.t_rx": "12:00:00",   # 之前 rx 的时间要保住
          "recent.-1.ok": 1,
      })

# ================================================================ 16) 流水/日志上限

s = new_state(cap_recent=3, cap_events=2, cap_logs=4, cap_help=2)
parse_text(s, "x1\nx2\nx3\nx4\nx5\n", ts="12:00:00")
if len(s["logs"]) == 4 and [x["text"] for x in s["logs"]] == ["x2", "x3", "x4", "x5"]:
    PASS += 1
    print("[ OK ] 日志上限 cap_logs=4 生效，丢最旧的保留最新")
else:
    FAIL += 1
    FAILED_NAMES.append("日志上限")
    print("[FAIL] 日志上限 cap_logs=4：实得 %r"
          % ([x["text"] for x in s["logs"]],))

# 流水条数也有上限
s2 = new_state(cap_recent=3, cap_events=2, cap_logs=4, cap_help=2)
for i in range(1, 6):
    parse_line(s2, "[tx] seq=%d id=0x123 dlc=1 data=11" % i)
if len(s2["recent"]) == 3 and s2["recent"][-1]["seq"] == 5:
    PASS += 1
    print("[ OK ] 收发流水上限 cap_recent=3 生效（保留 seq 3,4,5）")
else:
    FAIL += 1
    FAILED_NAMES.append("流水上限")
    print("[FAIL] 收发流水上限 cap_recent=3：条数 %d，最后 seq %r"
          % (len(s2["recent"]), s2["recent"][-1]["seq"] if s2["recent"] else None))

# ================================================================ 17) 命令校验

CMD_CASES = [
    ("s", True), ("t", True), ("r", True), ("c", True), ("h", True),
    ("b 250000", True), ("b 125000", True), ("b 1000000", True),
    ("i 0x123", True), ("i 0x7FF", True), ("p 100", True), ("p 10", True),
    ("p 10000", True), ("m loop", True), ("m bus", True),
    ("f 0x123 0x7FF", True), ("u 100", True), ("u 1", True),
    # 拒绝：非法波特率 / 超范围 ID / 周期越界 / ID 超 11 位 / 未知命令
    ("b 123456", False), ("i 0x800", False), ("p 5", False), ("p 20000", False),
    ("m fast", False), ("f 0x123", False), ("u 0", False), ("x", False),
    ("s; reboot", False), ("", False),
]
for cmd, want_ok in CMD_CASES:
    got, err = validate_cmd(cmd)
    if (err is None) == want_ok:
        PASS += 1
        print("[ OK ] 命令校验 %-16r -> %s" % (cmd, "接受" if want_ok else "拒绝"))
    else:
        FAIL += 1
        FAILED_NAMES.append("命令校验 %r" % cmd)
        print("[FAIL] 命令校验 %-16r 期望 %s，实得 %s（%s）"
              % (cmd, "接受" if want_ok else "拒绝",
                 "接受" if err is None else "拒绝", err))

# 命令规范化：多个空格压成一个
norm, err = validate_cmd("  b   250000  ")
if norm == "b 250000" and err is None:
    PASS += 1
    print("[ OK ] 命令规范化：多空格压成 'b 250000'")
else:
    FAIL += 1
    FAILED_NAMES.append("命令规范化")
    print("[FAIL] 命令规范化：实得 %r / %r" % (norm, err))

# ================================================================ F103 兼容（双节点可视化）
#
# 目标是同一套解析器/网页同时服务 ESP32（COM4）与 F103（COM6）。
# 两端 stat 行格式不同，这里逐字段固定住 F103 的解析行为。

s = fresh()
check("F103 stat：特有字段全部解析（skip/other/hwerr/err/bof/rcv/latched/sup）", s,
      "[stat] tx=24 ok=24 fail=0 skip=0 | rx=24 match=0 peer=24 other=0 "
      "mismatch=0 drop=0 hwerr=0 | err=0 bof=0 rcv=0 latched=0 | ec=0/0 | "
      "can_state=2 sup=0", {
          "stats.tx": 24, "stats.rx": 24, "stats.peer": 24,
          "stats.skip": 0, "stats.other": 0, "stats.hwerr": 0,
          "stats.err": 0, "stats.bof": 0, "stats.rcv": 0,
          "stats.latched": 0, "stats.sup": 0,
      })

# `ec=tec/rec` 是 F103 的合写格式，必须拆成标准 tec/rec，
# 否则"链路健康"面板在 F103 侧永远读到 0/0（假绿）。
s = fresh()
check("F103 stat：ec=128/0 拆成 tec=128 rec=0", s,
      "[stat] tx=100 ok=98 fail=2 skip=1 | rx=90 match=0 peer=88 other=2 "
      "mismatch=0 drop=0 hwerr=1 | err=3 bof=0 rcv=2 latched=1 | ec=128/0 | "
      "can_state=6 sup=2", {
          "stats.tec": 128, "stats.rec": 0,
          "stats.bof": 0, "stats.err": 3,
      })

# latched=1 要归到与 ESP32 [evt] kind=latched 同一个标志，网页只认这一个。
s = fresh()
check("F103 stat：latched=1 归到 fault.latched", s,
      "[stat] tx=10 ok=10 fail=0 skip=0 | rx=10 match=0 peer=10 other=0 "
      "mismatch=0 drop=0 hwerr=0 | err=0 bof=0 rcv=0 latched=1 | ec=0/0 | "
      "can_state=2 sup=2", {
          "stats.latched": 1,
          "fault.latched": True,
      })

# can_state 是 HAL 原始枚举，要映射成与 ESP32 同名的 state 字符串。
s = fresh()
check("F103 stat：can_state=2 归一为 RUN", s,
      "[stat] tx=10 ok=10 fail=0 skip=0 | rx=10 match=0 peer=10 other=0 "
      "mismatch=0 drop=0 hwerr=0 | err=0 bof=0 rcv=0 latched=0 | ec=0/0 | "
      "can_state=2 sup=0", {
          "stats.state": "RUN",
      })

s = fresh()
check("F103 stat：can_state=6 归一为 BUSOFF", s,
      "[stat] tx=10 ok=10 fail=0 skip=0 | rx=10 match=0 peer=10 other=0 "
      "mismatch=0 drop=0 hwerr=0 | err=0 bof=0 rcv=0 latched=0 | ec=128/0 | "
      "can_state=6 sup=0", {
          "stats.state": "BUSOFF",
      })

# F103 的 [rx] 没有 seq / ok，用 t=<ms> 绝对时刻；不能崩，也不能伪造 ok=0 去报 mismatch。
s = fresh()
check("F103 rx：无 seq/ok、用 t=ms，不崩且不产生假 mismatch", s,
      "[rx] id=0x102 ide=0 dlc=8 data=1D 00 E4 05 A5 5A C3 3C t=11181ms", {
          "recent.0.idHex": "0x102",
          "recent.0.ok": None,
          "recent.0.dataRx.0": 0x1D,
          "events": [],
      })

# F103 的 [txe] 是排障探针，不能被当成正式 [tx] 计入统计。
s = fresh()
check("F103 txe：探针帧不当作正式 tx", s,
      "[txe] seq=3 id=0x020051C3 ide=4 dlc=8 data=A8 A9 AA AB AC AD AE AF result=OK", {
          "stats.tx": 0,
          "recent": [],
      })

# F103 的启动横幅是**裸行**（没有 [tag] 前缀），格式与 ESP32 完全不同。
# 双节点看板要显示 F103 的模式/波特率/ID，必须能认出这两行。
s = fresh()
check("F103 横幅：裸行 mode=/baud= 被识别为 boot", s,
      "CAN1 PA11=CAN_RX PA12=CAN_TX  mode=NORMAL  baud=500000 bit/s", {
          "rec.kind": "boot",
          "dev.mode": "normal",
          "dev.rate": 500000,
          "dev.fw_name": "f103_can_loopback",
      })

s = fresh()
check("F103 横幅：TX: std id= 行被识别为 cfg", s,
      "TX: std id=0x101  period=500ms  data[4..7]=A5 5A C3 3C", {
          "rec.kind": "cfg",
          "dev.tx_id": 0x101,
          "dev.period": 500,
      })

# 普通噪声行仍应是 raw，不能被误判成横幅
s = fresh()
check("裸行噪声：仍归为 raw，不误判", s,
      "some random debug output here", {
          "rec.kind": "raw",
          "dev.mode": None,
      })

# ---- ide= 归一化：两端语义不同，必须都能识别 ----
# ESP32 打 f.ext：0=标准，1=扩展
# F103 打 HAL 常量：CAN_ID_STD=0x00，CAN_ID_EXT=0x04（见 stm32f1xx_hal_can.h:435-436）

s = fresh()
check("ide 归一化：ESP32 ide=1 记为扩展帧", s,
      "[rx] seq=1 id=0x20051C3 ide=1 dlc=0 data=00 00 00 00 00 00 00 00 lat=n/a ok=0", {
          "recent.0.ext": 1,
      })

s = fresh()
check("ide 归一化：F103 ide=4（CAN_ID_EXT）也记为扩展帧", s,
      "[rx] id=0x20051C3 ide=4 dlc=0 data=00 00 00 00 00 00 00 00 t=11181ms", {
          "recent.0.ext": 1,
      })

s = fresh()
check("ide 归一化：两端标准帧 ide=0 都记为 0", s,
      "[rx] id=0x102 ide=0 dlc=8 data=1D 00 E4 05 A5 5A C3 3C t=11181ms", {
          "recent.0.ext": 0,
      })

# ================================================================ 汇总

print()
print("=== 通过 %d / 失败 %d ===" % (PASS, FAIL))
if FAILED_NAMES:
    print("失败用例：")
    for n in FAILED_NAMES:
        print("  - " + n)
sys.exit(1 if FAIL else 0)
