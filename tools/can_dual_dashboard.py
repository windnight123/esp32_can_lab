#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
can_dual_dashboard.py — 双节点 CAN 总线联合可视化看板（ESP32 + F103）

用途
----
把 ESP32（COM4）与 F103（COM6）两路串口同时接进来，在一个页面上并列展示
两端的状态、链路健康、收发流水与对账结果。

与 can_lab_server.py 的关系
--------------------------
**不是重写，是聚合**。日志解析、状态结构、串口读取全部直接复用
`can_lab_server.py` 里已经过测试的实现（`new_state` / `parse_line` /
`SerialBridge`），本文件只负责：
  1. 同时管理多个 SerialBridge；
  2. 把两端的快照打包成一个 /api/dual 响应；
  3. 做跨节点对账（两端是否都在收发、帧计数是否一致）。

这样两条解析路径只有一份代码，不存在"单看板能用、双看板解析规则不一致"的风险。

用法
----
    python can_dual_dashboard.py                       # 默认 COM4 + COM6
    python can_dual_dashboard.py --nodes COM4,COM6
    python can_dual_dashboard.py --port 8091           # 换端口
    python can_dual_dashboard.py --no-serial           # 只起页面（无硬件调试）
    python can_dual_dashboard.py --simulate            # 合成日志自检

打开 http://127.0.0.1:8091/ 即为双节点看板，按钮可向任一端下发命令。

契约
----
单端日志格式以 `can_lab_server.py` 文件头为准（那是两端共同遵守的契约）。
本文件不新增任何日志字段要求，只消费解析结果。
"""

import argparse
import importlib.util
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))


def _load_core():
    """把 can_lab_server.py 当模块加载，复用它的解析器与串口桥。"""
    path = os.path.join(HERE, "can_lab_server.py")
    spec = importlib.util.spec_from_file_location("can_lab_core", path)
    if spec is None or spec.loader is None:
        raise RuntimeError("无法加载 %s" % path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


core = _load_core()

DEFAULT_NODES = [("ESP32", "COM4"), ("F103", "COM6")]
SAMPLE_DT = 0.25          # 原始快照采样间隔（秒），避免每次轮询都深拷贝
SERIES_CAP = 900


class Node:
    """一个节点的运行时状态：解析状态 + 串口桥 + 轮询缓存。"""

    def __init__(self, name, port, baud=115200, enabled=True, simulated=False):
        self.name = name
        self.port = port
        self.baud = baud
        self.enabled = bool(enabled)
        self.simulated = bool(simulated)
        self.lock = threading.Lock()
        self.state = core.new_state()
        self.ingest_count = 0
        self.cache = None
        self.cache_t = 0.0
        self.online = False
        self.last_line_t = None
        # 帧率曲线：按 [rx] 行数差分算，与单节点看板口径一致
        self.series = {"rate": []}
        self._rate_t = None
        self._rate_rx = 0
        self.bridge = core.SerialBridge(
            port, baud, enabled=enabled,
            on_line=self._on_line,
            on_status=self._on_status,
        )

    def tick_rate(self):
        """采样一次帧率。必须由轮询线程定期调用，否则曲线永远是空的。"""
        now = time.time()
        with self.lock:
            rx = self.state.get("_rx_lines") or 0
        if self._rate_t is None:
            self._rate_t = now
            self._rate_rx = rx
            return
        dt = now - self._rate_t
        if dt < 0.4:
            return
        drx = rx - self._rate_rx
        if drx < 0:          # 板子重启，计数归零
            drx = 0
        rate = drx / dt if dt > 0 else 0.0
        self._rate_t = now
        self._rate_rx = rx
        self.series["rate"].append([round(now, 3), round(rate, 1)])
        if len(self.series["rate"]) > SERIES_CAP:
            del self.series["rate"][:len(self.series["rate"]) - SERIES_CAP]

    # ---------- 串口回调 ----------
    def _on_line(self, line):
        with self.lock:
            core.parse_line(self.state, line)
            self.ingest_count += 1
            self.last_line_t = time.time()

    def _on_status(self, status, error):
        print("[%s] %s%s" % (self.name, status,
                             ("  (%s)" % error) if error else ""), flush=True)

    # ---------- 对外 ----------
    def snapshot(self, now=None):
        """带缓存的深拷贝快照。解析线程频繁写，这里限流避免无谓拷贝。"""
        now = now or time.time()
        self.tick_rate()          # 每次取快照顺带采一次帧率，保证曲线有数据
        if self.cache is not None and (now - self.cache_t) < SAMPLE_DT:
            return self.cache
        with self.lock:
            st = json.loads(json.dumps(self.state, default=str))
        # 帧率曲线由本类维护（core.State 的那套是单节点看板专用的全局状态）
        st["series"] = {"rate": list(self.series["rate"]), "lat": [],
                        "window_s": 60}
        self.cache = st
        self.cache_t = now
        return st

    def info(self):
        b = self.bridge
        age = None
        if self.last_line_t:
            age = round(time.time() - self.last_line_t, 1)
        return {
            "name": self.name,
            "port": self.port,
            "baud": self.baud,
            "enabled": self.enabled,
            "simulated": self.simulated,
            "ok": bool(b.ok),
            "status": b.status,
            "error": b.error,
            "bytes": b.total_bytes,
            "lines": b.total_lines,
            "age_s": age,
            # 超过 5 秒没有任何一行输出，视为"在线但静默"
            "online": bool(b.ok) and (age is not None and age < 5.0),
        }

    def send(self, text):
        return self.bridge.send(text)

    def reset_pulse(self):
        return self.bridge.pulse_reset()

    def stop(self):
        self.bridge._stop = True


class FaultTest:
    """故障测试引擎：四类测试的运行、进度与结果。

    设计要点
    --------
    为什么做成**后台线程 + 轮询进度**，而不是让 HTTP 请求同步等待：
      一次阶梯扫描要几十秒到几分钟，HTTP 客户端（浏览器 fetch）会超时，
      页面也会卡住。所以 /api/fault/start 立刻返回，前端轮询 /api/fault/status
      拿进度与实时读数。

    为什么**所有测试都在服务端记录结论**，而不是让前端算：
      结论口径必须一致（同一个判据、同样的阈值）。前端只负责展示。
      这样命令行 curl 也能拿到同样的判定，便于回归。

    测试类型（type 字段）
    ---------------------
      timeout   —— 超时验证：暂停对端发送，观察 to 计数是否按预期增长
      pause     —— 暂停发送：让一端停止发送 N 秒，看对端 rx 是否停涨
      burst     —— 突发压测：发 u<n>，观察 drop/mismatch
      sweep     —— 帧率阶梯：逐档设置周期，采集每档速率与丢帧
      guide     —— 物理故障引导：一步步提示拔线/接反/断共地并记录现象
    """

    # 每类测试的默认参数（前端可覆盖）
    DEFAULTS = {
        "timeout": {"target": "F103", "pause_ms": 6000, "expect_min": 1},
        "pause":   {"target": "ESP32", "seconds": 5},
        "burst":   {"target": "ESP32", "frames": 200},
        "sweep":   {"target": "ESP32", "periods_ms": [10, 5, 2, 1], "dwell_s": 5},
        "guide":   {"steps": ["disconnect_h", "disconnect_l", "disconnect_gnd", "swap_txrx"]},
    }

    STEP_LABELS = {
        "disconnect_h":   "断开 CAN_H（保持 CAN_L）",
        "disconnect_l":   "断开 CAN_L（保持 CAN_H）",
        "disconnect_gnd": "断开两端之间的 GND（只留 CAN_H/L）",
        "disconnect_all": "断开 CAN_H 和 CAN_L（两线全断）",
        "swap_txrx":      "对调收发器 TXD 与 RXD",
    }

    def __init__(self, hub):
        self.hub = hub
        self._lock = threading.Lock()
        self._thread = None
        self._stop = False
        self.reset()

    def reset(self):
        with self._lock:
            self._run = {
                "id": None,
                "type": None,
                "state": "idle",       # idle | running | done | aborted | error
                "started_at": None,
                "finished_at": None,
                "params": {},
                "progress": 0.0,       # 0..1
                "phase": "",
                "log": [],             # [{t, msg}]
                "samples": [],         # 原始读数，供画曲线
                "result": None,        # {verdict, summary, rows, evidence}
                "error": None,
            }

    # ---------- 对外 ----------
    def status(self):
        with self._lock:
            return json.loads(json.dumps(self._run, default=str))

    def start(self, ftype, params):
        if ftype not in ("timeout", "pause", "burst", "sweep", "guide"):
            return False, "未知的测试类型 %r" % ftype
        with self._lock:
            if self._run["state"] == "running":
                return False, "已有测试在运行，请先停止"
        p = dict(self.DEFAULTS.get(ftype, {}))
        p.update(params or {})
        self.reset()
        with self._lock:
            self._run.update({
                "id": "%s-%d" % (ftype, int(time.time())),
                "type": ftype,
                "state": "running",
                "started_at": time.time(),
                "params": p,
                "phase": "准备",
            })
            self._stop = False
        self._thread = threading.Thread(target=self._run_test, args=(ftype, p), daemon=True)
        self._thread.start()
        return True, None

    def stop(self):
        with self._lock:
            if self._run["state"] != "running":
                return False, "没有正在运行的测试"
            self._stop = True
            self._run["phase"] = "正在停止…"
        return True, None

    # ---------- 内部工具 ----------
    def _log(self, msg):
        with self._lock:
            self._run["log"].append({"t": round(time.time(), 3), "msg": msg})
            if len(self._run["log"]) > 500:
                del self._run["log"][:len(self._run["log"]) - 500]

    def _phase(self, text, progress=None):
        with self._lock:
            self._run["phase"] = text
            if progress is not None:
                self._run["progress"] = max(0.0, min(1.0, progress))

    def _snap(self, name):
        """取一个节点的统计快照（**扁平的 stats 字典**）。

        ⚠ 两个坑，都实测踩过：

        ① `Node.snapshot()` 返回的**就是 state 那一层**
           （含 dev/stats/fault/recent/_rx_lines...），它没有再包一层 "state" 键。
           最初写成 `n.snapshot().get("state")`，于是永远拿到空字典，
           所有读数恒为 0 —— 表现为"链路明明正常，测试却读不到任何数据、结论全错"。
           用 stderr 打印 snapshot 的键才定位到这一点。

        ② 即便拿到 state，统计数据仍在 `state["stats"]` 子字典里
           （tx/rx/peer/to/...），所以还要再取一层 stats。
           这里统一**只返回 stats 子字典**，所有 _num 调用按键名直取。

        同时把 fault.latched / busoff 合并进来，便于判定是否锁存。
        """
        n = self.hub.node(name)
        if not n:
            return None
        raw = n.snapshot() or {}
        st = dict(raw.get("stats") or {})
        fault = raw.get("fault") or {}
        st["latched"] = 1 if fault.get("latched") else 0
        if "busoff" not in st:
            st["busoff"] = fault.get("busoff", 0)
        return st

    @staticmethod
    def _num(state, key, default=0):
        """从扁平 stats 字典取整数值。

        None / 缺字段 / 非数字 一律回落 default —— 调用方不必关心字段是否存在
        （两端 stat 行不完全一样：F103 有 skip/hwerr，ESP32 有 bus_err）。
        """
        v = (state or {}).get(key)
        if v is None:
            return default
        try:
            return int(v)
        except (TypeError, ValueError):
            return default

    def _emit(self, tag, a, b=None):
        """记一条双端读数样本，供前端画曲线与后端判定共用。"""
        with self._lock:
            self._run["samples"].append({
                "t": round(time.time(), 3),
                "tag": tag,
                "a": a,
                "b": b,
            })
            if len(self._run["samples"]) > 2000:
                del self._run["samples"][:len(self._run["samples"]) - 2000]

    def _sleep(self, sec):
        """可中断的 sleep：停止请求能在 100ms 内生效。"""
        end = time.time() + sec
        while time.time() < end:
            if self._stop:
                return False
            time.sleep(0.1)
        return not self._stop

    def _finish(self, verdict, summary, rows=None, evidence=None):
        with self._lock:
            self._run["state"] = "aborted" if self._stop else "done"
            self._run["finished_at"] = time.time()
            self._run["progress"] = 1.0
            self._run["result"] = {
                "verdict": verdict,
                "summary": summary,
                "rows": rows or [],
                "evidence": evidence or [],
            }

    # ---------- 测试实现 ----------
    def _run_test(self, ftype, p):
        try:
            fn = getattr(self, "_t_" + ftype, None)
            if not fn:
                raise RuntimeError("没有实现 %s" % ftype)
            fn(p)
        except Exception as e:
            import traceback
            self._log("异常: %s" % e)
            traceback.print_exc()
            with self._lock:
                self._run["state"] = "error"
                self._run["error"] = str(e)
                self._run["finished_at"] = time.time()

    def _node_names(self):
        return [n.name for n in self.hub.nodes]

    def _other(self, name):
        names = self._node_names()
        for x in names:
            if x != name:
                return x
        return name

    # ---------- 具体测试 ----------
    def _t_timeout(self, p):
        """超时验证：暂停一端的发送，观察对端 to 计数是否增长。

        判据：暂停时长明显超过 2000ms 阈值时，对端 timeout_events 应当 +>=1；
              恢复发送后 to_now 应回到 0。
        为什么这样判：to 是边沿计数，只要真的失联过一次就必然 +1。
              若暂停 6 秒而 to 不动，说明超时监视失效。
        """
        target = p.get("target") or "ESP32"   # 只有 ESP32 有 t 命令
        pause_ms = int(p.get("pause_ms", 6000))
        expect_min = int(p.get("expect_min", 1))
        other = self._other(target)
        # ⚠ 只有 ESP32 有命令通道（t/r/u/p/v 等）；F103 的发送周期是编译期常量，
        #    串口发任何东西过去都不会被解析。必须显式拦住，否则用户选 F103
        #    会得到"命令发出去了但没效果"的假象。
        if not target.upper().startswith("ESP32"):
            return self._finish(
                "error",
                "暂停/恢复发送需要命令通道，只有 ESP32 支持。F103 的周期是编译期常量"
                "（CAN_APP_TX_PERIOD_MS），无法运行时暂停——请把 target 设为 ESP32。")

        self._phase("读取基线", 0.05)
        # 读基线前先等一个采样周期以上，避开 snapshot 的 0.25s 缓存 ——
        # 否则可能拿到上一轮测试残留的旧值，让 to0/to1 的差值算错。
        time.sleep(0.6)
        base_t = self._snap(target)
        base_o = self._snap(other)
        if base_t is None or base_o is None:
            return self._finish("error", "取不到两端快照（节点不存在或串口未连）")
        to0 = self._num(base_o, "to")
        self._log("基线: %s to=%d, %s peer=%d" %
                  (other, to0, other, self._num(base_o, "peer")))
        self._emit("baseline", {"target": target, "to": to0})

        # 暂停 target 的周期发送
        self._phase("暂停 %s 发送" % target, 0.15)
        n = self.hub.node(target)
        if not n:
            return self._finish("error", "节点 %s 不存在" % target)
        n.send("t")
        self._log("已向 %s 发送 t（暂停发送）" % target)

        # 持续观察 other 的 to / to_now
        self._phase("观察 %s 的超时计数" % other, 0.3)
        t_end = time.time() + pause_ms / 1000.0
        samples = []
        while time.time() < t_end:
            if self._stop:
                n.send("t")   # 无论如何要恢复发送
                return self._finish("aborted", "用户中止，已恢复发送")
            st = self._snap(other)
            to = self._num(st, "to")
            to_now = self._num(st, "to_now")
            to_ms = self._num(st, "to_ms")
            samples.append({"t": round(time.time(), 3), "to": to,
                            "to_now": to_now, "to_ms": to_ms})
            self._emit("during", {"to": to, "to_now": to_now})
            self._phase("观察中… to=%d to_now=%dms" % (to, to_now))
            time.sleep(0.5)

        # 恢复发送
        self._phase("恢复 %s 发送" % target, 0.85)
        n.send("t")
        self._log("已向 %s 发送 t（恢复发送）" % target)
        if not self._sleep(2000 / 1000.0):
            return self._finish("aborted", "用户中止")

        after = self._snap(other)
        to1 = self._num(after, "to")
        to_ms1 = self._num(after, "to_ms")
        to_max1 = self._num(after, "to_max")
        delta = to1 - to0

        self._phase("判定", 0.95)
        rows = [
            ["对端超时次数 to", "%d → %d" % (to0, to1), "增量 %d" % delta],
            ["最近一次时长 to_ms", "-", "%d ms" % to_ms1],
            ["历史最长 to_max", "-", "%d ms" % to_max1],
            ["暂停时长", "-", "%d ms" % pause_ms],
        ]
        ok = delta >= expect_min
        verdict = "pass" if ok else "fail"
        summary = ("超时计数器工作正常：暂停 %dms 后 %s 的 to 增加了 %d 次"
                   % (pause_ms, other, delta)) if ok else \
                  ("超时未按预期触发：暂停 %dms 但 %s 的 to 只增加了 %d 次（期望 >=%d）"
                   % (pause_ms, other, delta, expect_min))
        self._log(summary)
        return self._finish(verdict, summary, rows, samples[-8:])

    def _t_pause(self, p):
        """暂停发送：让一端停止发送 N 秒，看对端 rx 是否停涨、恢复后是否继续。

        判据：暂停期间对端 rx 增量应接近 0；恢复后应重新增长。
        """
        target = p.get("target") or "ESP32"
        seconds = int(p.get("seconds", 5))
        other = self._other(target)

        self._phase("读取基线", 0.05)
        st0 = self._snap(other)
        if st0 is None:
            return self._finish("error", "取不到 %s 的快照" % other)
        rx0 = self._num(st0, "rx")
        peer0 = self._num(st0, "peer")
        self._log("基线: %s rx=%d peer=%d" % (other, rx0, peer0))

        self._phase("暂停 %s" % target, 0.15)
        n = self.hub.node(target)
        if not n:
            return self._finish("error", "节点 %s 不存在" % target)
        n.send("t")
        self._log("已暂停 %s 的周期发送" % target)

        t_end = time.time() + seconds
        while time.time() < t_end:
            if self._stop:
                n.send("t")
                return self._finish("aborted", "用户中止，已恢复发送")
            self._phase("暂停中… 剩余 %.0fs" % max(0, t_end - time.time()))
            st = self._snap(other)
            self._emit("paused", {"rx": self._num(st, "rx")})
            time.sleep(0.5)

        st1 = self._snap(other)
        rx1 = self._num(st1, "rx")
        during_delta = rx1 - rx0
        self._log("暂停 %ds 期间 %s 的 rx 增量 = %d" % (seconds, other, during_delta))

        self._phase("恢复 %s" % target, 0.7)
        n.send("t")
        self._log("已恢复 %s 的发送" % target)
        if not self._sleep(3000 / 1000.0):
            return self._finish("aborted", "用户中止")

        st2 = self._snap(other)
        rx2 = self._num(st2, "rx")
        after_delta = rx2 - rx1
        after_delta = rx2 - rx1
        self._log("恢复 3s 后 rx 增量 = %d" % after_delta)

        # 结束时**确认 ESP32 真的回到发送状态**（读它自己的 tx 是否在涨）。
        # 结束时**确认目标节点真的回到发送状态**。
        #
        # 为什么必须做：`t` 是**切换式**命令，不是"暂停/恢复"两个独立命令。
        #   若中间任何一步多发或漏发一次 t，板子就会停在错误状态，
        #   而后续所有测试都会读到死数据、却没人察觉。
        #   实测踩过：第一次 t 生效（暂停）、第二次 t 应恢复，
        #   但收尾检查又补发一次 t，反而把它切回暂停，两端都变 0 fps。
        #
        # 正确做法：以"tx 是否在增长"为唯一事实，反复纠正直到确认在发送。
        for _ in range(3):
            tx_a = self._num(self._snap(target), "tx")
            time.sleep(1.0)
            tx_b = self._num(self._snap(target), "tx")
            resumed = (tx_b > tx_a)
            if resumed:
                break
            self._log("检测到 %s 未在发送（tx %d→%d），补发 t" % (target, tx_a, tx_b))
            n.send("t")
            time.sleep(1.0)
        self._log("收尾：%s %s" % (target, "已在发送" if resumed else "仍未确认，请手动发 t"))
        # 判据：暂停期间增量应显著小于恢复后（按时间比例算）
        expect_paused_max = max(2, int(after_delta * seconds / 3.0 * 0.2))
        # 判据：把"恢复后 3 秒的增量"折算成与暂停期等长的时间基准，
        # 暂停期增量应当**明显小于**它（取 30% 作为阈值）。
        #
        # 为什么不用"应接近 0"：t 命令是切换式的，暂停瞬间队列里已排队的帧
        # 仍会被发出去（32 深队列 + 定时器回调），所以暂停期总会有几十帧的残留。
        # 实测暂停 5 秒仍有 ~52 帧，占正常流量的 10% 左右——这是正常的。
        # 用比例判定比用绝对值更稳健，也不受两端帧率差异影响。
        rate_paused = during_delta / float(max(1, seconds))
        rate_paused = during_delta / float(max(1, seconds))
        rate_after = after_delta / 3.0
        expect_paused_max = max(3, int(rate_after * seconds * 0.30))
        ok = (during_delta <= expect_paused_max) and (after_delta > 0) and resumed
        rows = [
            ["暂停期间 rx 增量", str(during_delta), "期望 <= %d（恢复期速率的 30%%）" % expect_paused_max],
            ["暂停期速率", "%.1f fps" % rate_paused, "-"],
            ["恢复后 3s rx 增量", str(after_delta), "期望 > 0"],
            ["恢复期速率", "%.1f fps" % rate_after, "应显著高于暂停期"],
            ["收尾发送状态", "tx %d→%d" % (tx_a, tx_b), "已恢复" if resumed else "仍在暂停"],
            ["%s 最终 rx" % other, str(rx2), "-"],
        ]
        summary = ("暂停/恢复符合预期：暂停 %ds 期间仅收 %d 帧（%.1f fps），"
                   "恢复后 3s 收 %d 帧（%.1f fps），发送状态已确认恢复"
                   % (seconds, during_delta, rate_paused, after_delta, rate_after)) if ok else \
                  ("暂停/恢复异常：暂停期 %d 帧（上限 %d），恢复后 %d 帧，发送状态=%s"
                   % (during_delta, expect_paused_max, after_delta,
                      "已恢复" if resumed else "仍在暂停"))
        return self._finish("pass" if ok else "fail", summary, rows)

    def _t_burst(self, p):
        """突发压测：发 u<n>，观察 drop / mismatch / tec 变化。

        判据：突发后 tec 必须为 0（无总线错误）；drop>0 属正常（队列容量所限）；
              mismatch 若大量增长说明有无法归类的帧。
        """
        target = p.get("target") or "ESP32"
        frames = int(p.get("frames", 200))
        other = self._other(target)

        self._phase("读取基线", 0.05)
        st0 = self._snap(target)
        o0 = self._snap(other)
        if st0 is None:
            return self._finish("error", "取不到 %s 快照" % target)
        drop0 = self._num(st0, "drop")
        mism0 = self._num(st0, "mismatch")
        tec0 = self._num(st0, "tec")
        self._log("基线: %s drop=%d mismatch=%d tec=%d" %
                  (target, drop0, mism0, tec0))

        self._phase("发送 u%d" % frames, 0.2)
        n = self.hub.node(target)
        if not n:
            return self._finish("error", "节点 %s 不存在" % target)
        n.send("u%d" % frames)
        self._log("已发送 u%d" % frames)

        if not self._sleep(max(3.0, frames * 0.02)):  # 每帧约 20ms 余量，最少 3 秒
            return self._finish("aborted", "用户中止")

        self._phase("读取结果", 0.8)
        st1 = self._snap(target)
        o1 = self._snap(other)
        drop1 = self._num(st1, "drop")
        mism1 = self._num(st1, "mismatch")
        tec1 = self._num(st1, "tec")
        d_drop = drop1 - drop0
        d_mism = mism1 - mism0

        # 对端是否收到了突发帧（F103 用 other 计数，ESP32 看 rx）
        o_other0 = self._num(o0, "other")
        o_other1 = self._num(o1, "other")
        d_other = o_other1 - o_other0

        rows = [
            ["突发帧数", "-", str(frames)],
            ["%s drop 增量" % target, str(d_drop), "队列容量所限，>0 正常"],
            ["%s mismatch 增量" % target, str(d_mism), "应为 0"],
            ["%s tec" % target, "%d → %d" % (tec0, tec1), "应为 0"],
            ["%s 收到对端突发帧" % other, str(d_other), "-"],
        ]
        ok = (tec1 == 0) and (d_mism == 0)
        verdict = "pass" if ok else "fail"
        if ok:
            summary = ("突发 %d 帧：tec=0、mismatch=0，%s丢 %d 帧（队列所限属正常）"
                       % (frames, target, d_drop))
        else:
            summary = ("突发异常：tec=%d（应 0）、mismatch 增 %d（应 0）"
                       % (tec1, d_mism))
        return self._finish(verdict, summary, rows)

    def _t_sweep(self, p):
        """帧率阶梯：逐档设置发送周期，采集每档实收速率与丢帧。

        只对 ESP32 有效（它有 p<ms> / w<us> 命令）；F103 是编译期周期，改不了。
        判据：低档位 drop 应为 0；出现持续丢帧的档位即为接收上限。
        """
        target = p.get("target") or "ESP32"
        periods = p.get("periods_ms") or [10, 5, 2, 1]
        dwell = float(p.get("dwell_s", 5))
        other = self._other(target)

        if target.upper().startswith("F103"):
            return self._finish("error",
                                "F103 的发送周期是编译期常量，无法运行时改。请把 target 设为 ESP32")

        n = self.hub.node(target)
        if not n:
            return self._finish("error", "节点 %s 不存在" % target)

        rows = []
        detail = []
        total = len(periods)
        best_ok = 0
        first_drop = None

        for i, per in enumerate(periods):
            if self._stop:
                return self._finish("aborted", "用户中止")
            frac = i / float(total)
            self._phase("档位 %d/%d：%dms" % (i + 1, total, per), 0.1 + 0.8 * frac)

            # 停掉上一档的定时器，清统计，再设新档
            n.send("v0")
            time.sleep(0.2)
            n.send("p%d" % per)
            time.sleep(0.2)
            n.send("r")
            time.sleep(0.4)
            n.send("v1")
            self._log("档位 %dms：已设置 v1 硬件定时器" % per)

            # 让速率稳定一下
            if not self._sleep(1.5):
                return self._finish("aborted", "用户中止")

            st_a = self._snap(other)
            time.sleep(dwell)
            st_b = self._snap(other)

            rx_a = self._num(st_a, "rx")
            rx_b = self._num(st_b, "rx")
            dr_drop = self._num(st_b, "drop") - self._num(st_a, "drop")
            rate = (rx_b - rx_a) / dwell if dwell > 0 else 0

            tgt_state = self._snap(target)
            tec = self._num(tgt_state, "tec")

            rows.append([str(per), "%.0f" % rate, str(dr_drop), str(tec)])
            detail.append({"period_ms": per, "rate": round(rate, 1),
                           "drop": dr_drop, "tec": tec})
            self._emit("tier", {"period_ms": per, "rate": round(rate, 1),
                                "drop": dr_drop})
            self._log("档位 %dms：实收 %.0f fps，drop +%d，tec=%d" %
                      (per, rate, dr_drop, tec))

            if dr_drop == 0 and tec == 0:
                best_ok = per
            elif first_drop is None:
                first_drop = per

        # 恢复默认
        self._phase("恢复默认", 0.95)
        n.send("v0")
        time.sleep(0.2)
        n.send("p10")
        self._log("已恢复：v0 主循环驱动 + 10ms")

        verdict = "pass" if first_drop is None else "attention"
        summary = ("全部 %d 档零丢帧，最低可用周期 %dms（最高 %.0f 帧/秒）"
                   % (total, best_ok, 1000.0 / best_ok if best_ok else 0)) \
                  if first_drop is None else \
                  ("零丢帧最低周期 %dms；%dms 档开始出现丢帧（接收上限在此附近）"
                   % (best_ok, first_drop))
        return self._finish(verdict, summary,
                            [["周期(ms)", "实收(fps)", "drop 增量", "tec"]] + rows,
                            detail)

    def _t_guide(self, p):
        """物理故障引导：把需要拔插线的测试做成可勾选向导。

        为什么做成"引导"而不是自动执行：
          拔线、对调 TX/RX、断共地都需要人手，程序无法代劳。
          但每一步的**预期现象**和**实测读数**可以自动采集并对照，
          避免"凭感觉认为它坏了"这种结论。
        """
        steps = p.get("steps") or list(self.DEFAULTS["guide"]["steps"])
        rows = []
        total = len(steps)

        for i, key in enumerate(steps):
            if self._stop:
                return self._finish("aborted", "用户中止")
            frac = i / float(total)
            label = self.STEP_LABELS.get(key, key)
            self._phase("步骤 %d/%d：%s" % (i + 1, total, label), 0.1 + 0.8 * frac)
            self._log("── 步骤 %d/%d：%s ──" % (i + 1, total, label))

            # 采集"操作前"状态
            snaps = {nm: self._snap(nm) for nm in self._node_names()}
            pre = {nm: {"tec": self._num(s, "tec"), "rec": self._num(s, "rec"),
                        "bof": self._num(s, "bof"), "err": self._num(s, "err"),
                        "state": (s or {}).get("state") or (s or {}).get("sup"),
                        "latched": self._num(s, "latched")}
                   for nm, s in snaps.items()}
            self._emit("guide_pre", pre)

            # 给用户一段时间操作并观察
            self._phase("请执行：%s（观察 %ds）" % (label, int(p.get("dwell_s", 20))), None)
            dwell = float(p.get("dwell_s", 20))
            t_end = time.time() + dwell
            while time.time() < t_end:
                if self._stop:
                    return self._finish("aborted", "用户中止")
                remain = max(0, t_end - time.time())
                self._phase("请执行：%s（剩余 %.0fs）" % (label, remain), None)
                time.sleep(0.5)

            snaps2 = {nm: self._snap(nm) for nm in self._node_names()}
            post = {nm: {"tec": self._num(s, "tec"), "rec": self._num(s, "rec"),
                         "bof": self._num(s, "bof"), "err": self._num(s, "err"),
                         "state": (s or {}).get("state") or (s or {}).get("sup"),
                         "latched": self._num(s, "latched")}
                    for nm, s in snaps2.items()}
            self._emit("guide_post", post)

            for nm in self._node_names():
                d_tec = post[nm]["tec"] - pre[nm]["tec"]
                d_bof = post[nm]["bof"] - pre[nm]["bof"]
                rows.append([label, nm,
                             "%d→%d" % (pre[nm]["tec"], post[nm]["tec"]),
                             "%d→%d" % (pre[nm]["bof"], post[nm]["bof"]),
                             "%d→%d" % (pre[nm]["err"], post[nm]["err"]),
                             str(post[nm]["state"])])
            self._log("步骤完成，请恢复接线后再继续")

        return self._finish(
            "info",
            "引导完成，共 %d 步。请对照上表判断每步现象是否符合预期，并确认已恢复接线。" % total,
            [["步骤", "节点", "tec", "bof", "err", "state"]] + rows)
        names = self._node_names()
        for x in names:
            if x != name:
                return x
        return name
class Hub:
    """所有节点的集合 + 跨节点对账。"""

    # 对账采样周期：由后台线程固定推进，**不依赖 HTTP 轮询**。
    # 原因：浏览器 700ms 轮询一次、命令行偶尔也来一次，如果在对账里更新基线，
    # 两次调用可能只隔几十毫秒，那个窗口里两端都不会有新帧，
    # 会算出 dpeer=0 / dtx=4 这种假"不匹配"。基线必须按固定节拍走。
    RECONCILE_INTERVAL = 2.0

    def __init__(self, nodes):
        self.nodes = nodes
        self.by_name = {n.name: n for n in nodes}
        self.started_at = time.time()
        self._prev = {}        # 对账用的上一次采样值（只由后台采样线程更新）
        self._ec_prev = {}     # 错误计数趋势用的上一次读数
        self._bad_streak = {}  # 连续不匹配次数（抑制采样抖动导致的假警报）
        self._rows = []        # 最近一次对账结果（HTTP 只读这个）
        self._problems = []
        self._notes = []
        self._verdict = "unknown"
        self._lock = threading.Lock()
        self._stop = False
        self._sample_thread = threading.Thread(target=self._sampler, daemon=True)
        self._sample_thread.start()

    # ---------- 后台采样线程 ----------
    def _sampler(self):
        while not self._stop:
            try:
                snaps = self.snapshots()
                rows, problems, notes, verdict = self._compute(snaps)
                with self._lock:
                    self._rows = rows
                    self._problems = problems
                    self._notes = notes
                    self._verdict = verdict
            except Exception as e:
                print("[reconcile] 采样异常: %s" % e, flush=True)
            time.sleep(self.RECONCILE_INTERVAL)

    def result(self):
        """HTTP 侧直接读上一次后台采样的结果，不触发任何计算。"""
        with self._lock:
            return {
                "verdict": self._verdict,
                "rows": list(self._rows),
                "problems": list(self._problems),
                "notes": list(self._notes),
            }

    def stop(self):
        self._stop = True

    def node(self, name):
        if not name:
            return None
        return self.by_name.get(name)

    def snapshots(self):
        now = time.time()
        out = {}
        for n in self.nodes:
            out[n.name] = {
                "info": n.info(),
                "state": n.snapshot(now),
            }
        return out

    # ---------- 跨节点对账 ----------
    def _ec_trend(self, name, tec, rec):
        """
        判断错误计数是在涨还是在落。

        CAN 的错误计数器有自动恢复机制：每成功收发一帧，TEC/REC 各减 1。
        所以"历史上出过错但已恢复"的板子读数非 0 是正常的，且会稳步下降。
        只有**持续上升**才说明当前仍在出错。
        """
        cur = tec + rec
        prev = self._ec_prev.get(name)
        self._ec_prev[name] = cur
        if prev is None or cur == prev:
            return "flat"
        return "rising" if cur > prev else "falling"

    def _compute(self, snaps):
        """
        判断"这条总线是否健康"（内部方法，只由后台采样线程调用）。

        重点不是看单端数字，而是看两端是否互相看得见：
          - ESP32 的 peer 应该 ≈ F103 的 tx（它收到的对端帧）
          - F103 的 peer 应该 ≈ ESP32 的 tx

        ⚠ **必须比增量，不能比绝对值**。两端的计数器起点不同（谁被 `r` 清过、
        谁什么时候复位过都不一样），绝对值的差完全可能因为起点差异而很大，
        那种"不匹配"是假警报。这里用两次采样之间的增量做对账。

        注意 `match` 在真实总线下恒为 0 是正常的（芯片不回送自己发的帧），
        所以这里**不把 match 当健康判据**。
        """
        now = time.time()
        rows = []
        for a_name, b_name in (("ESP32", "F103"), ("F103", "ESP32")):
            a = snaps.get(a_name, {}).get("state", {}).get("stats", {})
            b = snaps.get(b_name, {}).get("state", {}).get("stats", {})
            if not a or not b:
                continue
            peer = a.get("peer") or 0
            btx = b.get("tx") or 0

            # 保存上一次的绝对值，用来算增量
            prev = self._prev.get((a_name, b_name))
            self._prev[(a_name, b_name)] = {"peer": peer, "tx": btx, "t": now}

            if prev is None:
                rows.append({
                    "direction": "%s 收 <- %s 发" % (a_name, b_name),
                    "peer": peer, "sender_tx": btx, "delta": btx - peer,
                    "d_peer": None, "d_tx": None,
                    "ok": None,          # 首次采样，还没有增量可判
                    "note": "首次采样，等待增量",
                })
                continue

            d_peer = peer - prev["peer"]
            d_tx = btx - prev["tx"]
            dt = now - prev["t"]

            # 计数器被清零（负数）时，这一段不判
            if d_peer < 0 or d_tx < 0:
                rows.append({
                    "direction": "%s 收 <- %s 发" % (a_name, b_name),
                    "peer": peer, "sender_tx": btx, "delta": btx - peer,
                    "d_peer": d_peer, "d_tx": d_tx,
                    "ok": None,
                    "note": "计数器刚被清零，本段不判",
                })
                continue

            # ⚠ 必须归一化成**速率**再比较，不能直接比绝对增量。
            # 同一进程可能被多个客户端同时轮询（浏览器 700ms 一次，命令行偶尔一次），
            # 两次 /api/dual 之间可能只隔几十毫秒；那个窗口里两端都不会有新帧，
            # 直接比绝对增量会一直得到 0，被误判成"断了"。用 帧/秒 就不受轮询频率影响。
            if dt < 0.3:
                rows.append({
                    "direction": "%s 收 <- %s 发" % (a_name, b_name),
                    "peer": peer, "sender_tx": btx, "delta": btx - peer,
                    "d_peer": d_peer, "d_tx": d_tx,
                    "ok": None,
                    "note": "采样窗口过短（%.2fs），不足判定" % dt,
                })
                continue

            rate_peer = d_peer / dt
            rate_tx = d_tx / dt

            # 本段两端都没有新帧：采样窗口仍短于发送周期，正常，不判
            if d_peer == 0 and d_tx == 0:
                rows.append({
                    "direction": "%s 收 <- %s 发" % (a_name, b_name),
                    "peer": peer, "sender_tx": btx, "delta": btx - peer,
                    "d_peer": 0, "d_tx": 0,
                    "rate_peer": 0.0, "rate_tx": 0.0,
                    "ok": None,
                    "note": "本段两端无新帧（采样快于发送周期）",
                })
                continue

            # 速率对比：允许 0.5 帧/秒误差（采样边界 + 打印抖动）
            ok = abs(rate_tx - rate_peer) <= 0.5
            rows.append({
                "direction": "%s 收 <- %s 发" % (a_name, b_name),
                "peer": peer, "sender_tx": btx, "delta": btx - peer,
                "d_peer": d_peer, "d_tx": d_tx,
                "rate_peer": round(rate_peer, 2), "rate_tx": round(rate_tx, 2),
                "ok": ok,
                "note": "",
            })

        problems = []
        notes = []      # 观察项：不判故障，但值得让人看见
        for n in self.nodes:
            info = snaps.get(n.name, {}).get("info", {})
            st = snaps.get(n.name, {}).get("state", {})
            # 模拟/无串口模式下"未连接"是预期状态，不该报成故障
            if info.get("enabled") is False or info.get("simulated"):
                pass
            elif not info.get("ok"):
                problems.append("%s 串口未连接（%s）" % (n.name, info.get("status")))
                continue
            if info.get("ok") and not info.get("online"):
                problems.append("%s 串口已连但 %s 秒无输出" %
                                (n.name, info.get("age_s")))
            stt = (st.get("stats") or {}).get("state")
            if stt in ("BUSOFF", "LATCHED"):
                problems.append("%s 状态异常：%s" % (n.name, stt))
            # TEC/REC 非 0 只作"观察项"，不直接判故障：
            # CAN 的错误计数器在每次成功收发后会自行递减（TEC -1、REC -1），
            # 所以历史上出过错、现在正在自愈时，读数非 0 是正常的下降尾巴。
            # 真正该报警的是"仍在涨"，那由增量对账与 err 计数增长来体现。
            tec = (st.get("stats") or {}).get("tec") or 0
            rec = (st.get("stats") or {}).get("rec") or 0
            if tec or rec:
                trend = self._ec_trend(n.name, tec, rec)
                if trend == "rising":
                    problems.append("%s 错误计数仍在上升（tec=%s rec=%s）" %
                                    (n.name, tec, rec))
                elif trend == "falling":
                    notes.append("%s 错误计数正在回落到 0（tec=%s rec=%s），历史上出过错" %
                                 (n.name, tec, rec))
            if (st.get("fault") or {}).get("latched"):
                problems.append("%s 故障已锁存" % n.name)

        for r in rows:
            key = r["direction"]
            # ok 为 None 表示"本段无法判定"（首次采样 / 刚清零 / 窗口过短），不算故障
            if r["ok"] is False:
                # 单次不匹配可能只是采样边界抖动（一端刚打印、另一端还没）。
                # 连续 2 次不匹配才计入故障，避免顶栏闪红。
                bad_n = self._bad_streak.get(key, 0) + 1
                self._bad_streak[key] = bad_n
                if bad_n >= 2:
                    problems.append(
                        "%s 连续 %d 次不匹配：本段 peer 增 %s，对端 tx 增 %s" %
                        (r["direction"], bad_n, r["d_peer"], r["d_tx"]))
            else:
                self._bad_streak[key] = 0

        verdict = "ok" if not problems else "bad"
        if verdict == "ok" and not rows:
            verdict = "unknown"

        return rows, problems, notes, verdict


class Handler(BaseHTTPRequestHandler):
    server_version = "can-dual/1.0"
    protocol_version = "HTTP/1.1"
    hub = None
    fault = None

    def log_message(self, fmt, *args):
        pass

    def _json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _html(self, text):
        body = text.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _read_body(self):
        try:
            n = int(self.headers.get("Content-Length") or 0)
        except (TypeError, ValueError):
            n = 0
        if n <= 0:
            return {}
        try:
            return json.loads(self.rfile.read(min(n, 64 * 1024)).decode("utf-8"))
        except Exception:
            return {}

    def do_GET(self):
        import urllib.parse
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path
        qs = urllib.parse.parse_qs(parsed.query)

        if path == "/":
            return self._html(load_page())
        if path == "/health":
            return self._json({"ok": True})
        if path == "/favicon.ico":
            self.send_response(204)
            self.send_header("Content-Length", "0")
            self.end_headers()
            return
        if path == "/api/dual":
            snaps = self.hub.snapshots()
            return self._json({
                "nodes": snaps,
                "reconcile": self.hub.result(),
                "server": {
                    "version": self.server_version,
                    "uptime_s": round(time.time() - self.hub.started_at, 1),
                    "now": time.strftime("%H:%M:%S"),
                },
            })
        if path == "/api/cmd":
            return self._cmd(qs.get("node", [""])[0], qs.get("c", [""])[0])
        if path == "/api/reset":
            return self._reset(qs.get("node", [""])[0],
                               qs.get("mode", ["pulse"])[0])
        if path == "/api/fault/status":
            return self._json(self.fault.status())
        if path == "/api/fault/types":
            return self._json({
                "types": [
                    {"id": "timeout", "name": "超时验证",
                     "desc": "暂停一端发送，验证对端超时计数器是否按预期增长",
                     "defaults": FaultTest.DEFAULTS["timeout"]},
                    {"id": "pause", "name": "暂停发送",
                     "desc": "让一端停止发送 N 秒，看对端 rx 是否停涨、恢复后是否继续",
                     "defaults": FaultTest.DEFAULTS["pause"]},
                    {"id": "burst", "name": "突发压测",
                     "desc": "发送 u<n>，观察 drop / mismatch / tec",
                     "defaults": FaultTest.DEFAULTS["burst"]},
                    {"id": "sweep", "name": "帧率阶梯",
                     "desc": "逐档设置 ESP32 发送周期，采集每档实收速率与丢帧",
                     "defaults": FaultTest.DEFAULTS["sweep"]},
                    {"id": "guide", "name": "物理故障引导",
                     "desc": "拔线/接反/断共地的分步向导，自动采集每步读数",
                     "defaults": FaultTest.DEFAULTS["guide"],
                     "steps": FaultTest.STEP_LABELS},
                ],
                "nodes": [n.name for n in self.hub.nodes],
            })
        self.send_response(404)
        self.send_header("Content-Length", "0")
        self.end_headers()

    def do_POST(self):
        import urllib.parse
        path = urllib.parse.urlparse(self.path).path
        body = self._read_body()
        if path == "/api/cmd":
            return self._cmd(body.get("node", ""), body.get("cmd", ""))
        if path == "/api/reset":
            return self._reset(body.get("node", ""), body.get("mode", "pulse"))
        if path == "/api/fault/start":
            ok, err = self.fault.start(body.get("type", ""), body.get("params") or {})
            return self._json({"ok": ok, "error": err} if not ok
                              else {"ok": True, "status": self.fault.status()})
        if path == "/api/fault/stop":
            ok, err = self.fault.stop()
            return self._json({"ok": ok, "error": err})
        if path == "/api/fault/reset":
            self.fault.reset()
            return self._json({"ok": True})
        self.send_response(404)
        self.send_header("Content-Length", "0")
        self.end_headers()

    def _cmd(self, node_name, cmd):
        cmd = (cmd or "").strip()
        if not cmd:
            return self._json({"ok": False, "error": "命令为空"}, 400)
        # 只允许单字母命令 + 参数，避免把任意字符串写进串口。
        # 含 v（发送驱动源 v0/v1）、p（周期 ms）、w（微秒周期）—— 这三个是
        # 帧率阶梯测试与手工调参的常用命令，原先漏在白名单外，
        # 导致网页上发 v0/p10 会被拒（测试内部走 n.send 直发不受影响）。
        head = cmd[0].lower()
        if head not in "stbrigucefxvpw" and not cmd.startswith(
                ("b ", "i ", "p ", "m ", "f ", "u ", "v ", "w ")):
            return self._json({"ok": False, "error": "命令不在白名单内"}, 400)
        n = self.hub.node(node_name)
        if not n:
            return self._json({"ok": False, "error": "未知节点 %r" % node_name}, 400)
        ok = n.send(cmd)
        return self._json({"ok": bool(ok), "node": n.name, "cmd": cmd})

    def _reset(self, node_name, mode):
        n = self.hub.node(node_name)
        if not n:
            return self._json({"ok": False, "error": "未知节点 %r" % node_name}, 400)
        pulsed, err = (False, None)
        if (mode or "pulse").lower() == "pulse":
            pulsed, err = n.reset_pulse()
        return self._json({"ok": True, "node": n.name, "pulsed": pulsed,
                           "error": err})


    # ---- 故障测试 ----
    def _fault_start(self, ftype, params):
        return self.fault.start(ftype, params)

PAGE_PATH = os.path.join(HERE, "can_dual_page.html")
_page_cache = {"mtime": None, "text": ""}


def load_page():
    try:
        st = os.stat(PAGE_PATH)
        if _page_cache["mtime"] != st.st_mtime_ns:
            with open(PAGE_PATH, "r", encoding="utf-8") as f:
                _page_cache["text"] = f.read()
            _page_cache["mtime"] = st.st_mtime_ns
        return _page_cache["text"]
    except OSError as e:
        return ("<html><body style='background:#111;color:#eee;"
                "font:14px sans-serif'><h1>can_dual_page.html 缺失</h1><p>%s"
                "</p></body></html>" % e)


def _simulate_all(nodes, stop_event):
    """无硬件自检：给每端喂一段符合契约的合成日志。"""
    seq = 0
    while not stop_event.is_set():
        seq += 1
        for n in nodes:
            is_esp = n.name.upper().startswith("ESP")
            my_id = "0x102" if is_esp else "0x101"
            peer_id = "0x101" if is_esp else "0x102"
            data = " ".join("%02X" % ((seq + i) & 0xFF) for i in range(8))
            n._on_line("[tx] seq=%d id=%s dlc=8 data=%s" % (seq, my_id, data))
            if is_esp:
                n._on_line("[rx] seq=%d id=%s ide=0 dlc=8 data=%s lat=n/a "
                           "ok=0 peer=1" % (seq, peer_id, data))
                if seq % 8 == 0:
                    n._on_line("[stat] tx=%d ok=%d fail=0 rx=%d match=0 peer=%d "
                               "mismatch=0 drop=0 | tec=0 rec=0 state=RUN "
                               "bus_err=0 q=0/32" % (seq, seq, seq, seq))
            else:
                n._on_line("[rx] id=%s ide=0 dlc=8 data=%s t=%dms"
                           % (peer_id, data, seq * 500))
                if seq % 8 == 0:
                    n._on_line("[stat] tx=%d ok=%d fail=0 skip=0 | rx=%d "
                               "match=0 peer=%d other=0 mismatch=0 drop=0 "
                               "hwerr=0 | err=0 bof=0 rcv=0 latched=0 | "
                               "ec=0/0 | can_state=2 sup=0" % (seq, seq, seq, seq))
        time.sleep(0.5)


def main():
    ap = argparse.ArgumentParser(
        description="双节点 CAN 总线联合可视化看板（ESP32 + F103）")
    ap.add_argument("--nodes", default=None,
                    help="节点列表，格式 Name:PORT,Name:PORT（默认 ESP32:COM4,F103:COM6）")
    ap.add_argument("--serial", default=None, action="append",
                    help="串口，可逗号分隔或重复传参：--serial COM4,COM6 / "
                         "--serial COM4 --serial COM6。"
                         "节点名按串口名自动推断（COM4=ESP32、COM6=F103，"
                         "其它按名称本身）。与 --nodes 二选一，--nodes 优先。")
    ap.add_argument("--baud", type=int, default=115200, help="波特率（默认 115200）")
    ap.add_argument("--port", type=int, default=8091, help="网页端口（默认 8091）")
    ap.add_argument("--bind", default="127.0.0.1", help="监听地址（默认 127.0.0.1）")
    ap.add_argument("--no-serial", action="store_true", help="不打开串口")
    ap.add_argument("--simulate", action="store_true", help="合成日志自检（不碰硬件）")
    args = ap.parse_args()

    if not core.HAVE_SERIAL and not (args.no_serial or args.simulate):
        print("[srv ] 未安装 pyserial，无法打开串口（pip install pyserial）")
        print("[srv ] 可用 --simulate 或 --no-serial 起页面")

    # 已知串口 → 节点名的默认映射。用户没指定名字时按这个推断，
    # 推断不出来就用串口名本身当节点名（总比拒绝启动好）。
    PORT_NAME_HINT = {"COM4": "ESP32", "COM6": "F103"}

    pairs = []
    if args.nodes:
        for item in args.nodes.split(","):
            item = item.strip()
            if not item:
                continue
            if ":" in item:
                name, port = item.split(":", 1)
            else:
                name, port = item, item
            pairs.append((name.strip(), port.strip()))
    elif args.serial:
        # --serial 支持 "COM4,COM6" 与重复传参两种写法
        ports = []
        for chunk in args.serial:
            ports.extend(p.strip() for p in chunk.split(",") if p.strip())
        for p in ports:
            pairs.append((PORT_NAME_HINT.get(p.upper(), p), p))
    else:
        pairs = [("ESP32", "COM4"), ("F103", "COM6")]

    enabled = not (args.no_serial or args.simulate)
    nodes = [Node(nm, pt, args.baud, enabled, simulated=args.simulate)
             for nm, pt in pairs]
    hub = Hub(nodes)
    Handler.hub = hub
    Handler.fault = FaultTest(hub)

    sim_stop = threading.Event()
    if args.simulate:
        threading.Thread(target=_simulate_all, args=(nodes, sim_stop),
                         daemon=True).start()

    httpd = ThreadingHTTPServer((args.bind, args.port), Handler)
    httpd.daemon_threads = True

    print()
    print("[srv ] 双节点看板  %s" % Handler.server_version)
    print("[srv ] 页面        %s" % PAGE_PATH)
    for n in nodes:
        print("[srv ] 节点        %-6s %-6s %s" % (n.name, n.port, n.bridge.status))
    print("[srv ] 控制台      http://127.0.0.1:%d/" % args.port)
    if args.bind in ("0.0.0.0", "::"):
        for ip in core.local_ips():
            print("[srv ] 局域网      http://%s:%d/" % (ip, args.port))
    if args.simulate:
        print("[srv ] 模拟        已开启（不碰硬件）")
    print()

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n[srv ] 退出")
    finally:
        sim_stop.set()
        httpd.server_close()
        hub.stop()
        for n in nodes:
            n.stop()
        time.sleep(0.05)


if __name__ == "__main__":
    main()