/**
  ******************************************************************************
  * @file    esp32_can_lab.ino
  * @brief   ESP32-S3 CAN 回环试验台 —— 主程序与串口命令层。
  ******************************************************************************
  * 分层：
  *   can_lab.cpp   驱动层：TWAI 生命周期、收发、统计、错误监督
  *   本文件        应用层：周期发送、回环校验、串口日志、命令解析
  *
  * 串口日志契约（PC 侧 can_lab_server.py 严格按此解析，改格式必须同步）：
  *   [boot] / [cfg] / [tx] / [rx] / [stat] / [evt] / [burst] / [flt] / [cmd] / [help]
  *
  * 命令集：s t b i p m f u r c h（见 print_help()）
  ******************************************************************************
  */

#include "can_lab.h"
#include <Arduino.h>

#define FW_VERSION "1.0.0"

/* 串口日志抽样比：每 N 帧打印一条。
 * 10ms 周期下 [tx]+[rx] 逐帧打印约需 19KB/s，而 115200 8N1 只有 11.5KB/s，
 * Serial.printf 阻塞会把主循环拖到约 22ms 一帧（实测只剩 44 帧/s，发送被拖慢
 * 而接收由中断驱动不受影响，于是出现 rx 远大于 tx 的假象）。
 * 取 10 后带宽降到 1/10，发送周期恢复真实的 10ms。
 * 改到 1 等于逐帧打印，10ms 周期下不可用。 */
#define CAN_LAB_LOG_EVERY_N 10U

/* ---- 运行状态 ---- */
static can_lab_cfg_t g_cfg;
static uint32_t g_tx_seq = 0;
static uint32_t g_last_tx_ms = 0;
static uint32_t g_last_report_ms = 0;
static uint32_t g_last_tx_tick = 0;      /* 用于算回环延迟 */
static uint8_t  g_last_tx_data[CAN_LAB_MAX_DLC];
static uint8_t  g_last_tx_dlc = 0;
static uint32_t g_pending_seq = 0;       /* 最近一帧待校验的序号 */
static uint32_t g_rx_log_div = 0;        /* 接收日志抽样计数器（仅用于打印节流） */
static uint32_t g_rx_total_seen = 0;     /* 已分类的接收帧总数（自适应抽样用） */
static uint32_t g_rx_rate_base = 0;      /* 上次统计时的接收累计 */
static uint32_t g_loop_count = 0;        /* 主循环迭代次数：用于判断瓶颈是"主循环跑不快"还是"CAN 发不快" */
static uint32_t g_tx_gap_max_ms = 0;     /* 相邻两次周期发送的最大间隔(ms) */
/* millis() 分辨率探针：记录观察到的"最小非零增量"与"同一毫秒内重复读到的次数" */
static uint32_t g_ms_prev = 0;           /* 上次读到的 millis */
static uint32_t g_ms_min_step = 0xFFFFFFFF; /* 观察到的最小非零步进 */
static uint32_t g_ms_same_cnt = 0;       /* 读到与上次相同值的次数 */
static uint32_t g_ms_step_cnt = 0;       /* 读到不同值的次数 */
static bool     g_use_tx_timer = false;  /* true = 用 esp_timer 驱动周期发送 */
static uint32_t g_tim_count = 0, g_tim_fail = 0, g_tim_seq = 0;
static uint32_t g_tim_gap_max_us = 0, g_tim_gap_last_us = 0, g_tim_cb_us_max = 0;
static uint32_t g_tx_gap_sum_ms = 0;     /* 间隔累计，用于算平均值 */
static uint32_t g_tx_gap_cnt = 0;        /* 间隔采样数 */
static can_lab_state_t g_prev_state = CAN_LAB_ST_STOPPED;
static can_lab_stats_t st_burst;         /* 压力测试结果暂存 */

/* 串口行缓冲 */
static char g_line[96];
static uint8_t g_line_len = 0;

/* ---- 工具 ---- */

static const char *state_name(can_lab_state_t s) {
  switch (s) {
    case CAN_LAB_ST_RUN:        return "RUN";
    case CAN_LAB_ST_BUSOFF:     return "BUSOFF";
    case CAN_LAB_ST_RECOVERING: return "RECOVERING";
    case CAN_LAB_ST_LATCHED:    return "LATCHED";
    default:                    return "STOPPED";
  }
}

static const char *mode_name(can_lab_mode_t m) {
  return (m == CAN_LAB_MODE_LOOP) ? "loop" : "bus";
}

static bool parse_u32(const char *s, uint32_t *out) {
  if (!s || !*s) return false;
  char *end = NULL;
  /* 支持 0x 前缀与十进制 */
  unsigned long v = strtoul(s, &end, 0);
  if (end == s) return false;
  *out = (uint32_t)v;
  return true;
}

/* ---- 日志输出（格式即契约，勿随意改） ---- */

static void print_boot(void) {
  Serial.printf("[boot] esp32_can_lab v%s  chip=%s  sdk=%s\n",
                FW_VERSION, ESP.getChipModel(), ESP.getSdkVersion());
}

/**
  * @brief 打印当前配置。
  * @note  只认应用层的 g_cfg 这一个事实源。
  *        早期版本这里调 can_lab_get_cfg() 读驱动层副本，而 i/p 命令只改应用层，
  *        导致「实际发的是 0x321，打印却说 0x123」的双事实源问题（实测抓出）。
  *        现在驱动层不再保存对外可见的配置，所有配置变更都先改 g_cfg 再下发给驱动。
  */
static void print_cfg(void) {
  Serial.printf("[cfg] mode=%s rate=%u id=0x%03X period=%u filter_id=0x%03X filter_mask=0x%03X\n",
                mode_name(g_cfg.mode), (unsigned)g_cfg.rate, (unsigned)g_cfg.tx_id,
                (unsigned)g_cfg.period_ms, (unsigned)g_cfg.filter_id,
                (unsigned)g_cfg.filter_mask);
}

static void print_stat(void) {
  /* 合并 esp_timer 发送统计（由回调写，主循环读） */
  if (g_use_tx_timer) {
    can_lab_tx_timer_stats(&g_tim_count, &g_tim_fail, &g_tim_seq,
                           &g_tim_gap_max_us, &g_tim_gap_last_us, &g_tim_cb_us_max);
  }
  can_lab_stats_t st;
  can_lab_stats(&st);
  can_lab_refresh_status();

  Serial.printf("[stat] tx=%u ok=%u fail=%u rx=%u match=%u peer=%u mismatch=%u drop=%u | "
                "tec=%u rec=%u state=%s bus_err=%u q=%u/%u loop=%u | tx_us_max=%u tx0=%u txerr=%d | gap_max=%u gap_avg=%u | ms_step=%u ms_same=%u | timer=%u tim_cnt=%u tim_fail=%u tim_gap_max=%u tim_cb_max=%u | to=%u to_ms=%u to_max=%u to_now=%u\n",
                (unsigned)st.tx_requested, (unsigned)st.tx_ok, (unsigned)st.tx_fail,
                (unsigned)st.rx_frames, (unsigned)st.match, (unsigned)st.rx_peer,
                (unsigned)st.rx_mismatch,
                (unsigned)st.rx_dropped,
                (unsigned)st.tec, (unsigned)st.rec, state_name(can_lab_state()),
                (unsigned)st.bus_err, (unsigned)can_lab_queue_depth(),
                (unsigned)can_lab_queue_capacity(),
                (unsigned)g_loop_count,
                (unsigned)st.tx_us_max, (unsigned)st.tx_us_zero,
                (int)st.tx_err_last,
                (unsigned)g_tx_gap_max_ms,
                (unsigned)((g_tx_gap_cnt > 0) ? (g_tx_gap_sum_ms / g_tx_gap_cnt) : 0),
                (unsigned)g_ms_min_step, (unsigned)g_ms_same_cnt,
                (unsigned)(g_use_tx_timer ? 1u : 0u),
                (unsigned)g_tim_count, (unsigned)g_tim_fail,
                (unsigned)g_tim_gap_max_us, (unsigned)g_tim_cb_us_max, (unsigned)st.timeout_events, (unsigned)st.timeout_ms_last, (unsigned)st.timeout_ms_max, (unsigned)st.timeout_active_ms);

  /* 刷新自适应抽样基准：下个窗口据此估算帧率 */
  g_rx_rate_base = g_rx_total_seen;
}

/* 帮助一律用纯 ASCII。8N1 串口下 UTF-8 中文在 IDE 监视器与抓取脚本里都会显示成
   `?`（实测 `s=??????`），现场调试时等于没有帮助信息。功能不受影响，纯粹是可读性。 */
static void print_help(void) {
  Serial.println("[help] s=status  t=pause/resume tx  b<rate>=bitrate  i<id>=tx id  p<ms>=period");
  Serial.println("[help] m<loop|bus>=mode  f<id> <mask>=filter  u<n>=burst  x<id>=send ext frame  r=clear stats  c=clear fault  h=help");
}

/* ---- 周期发送 + 回环校验 ---- */

static void do_periodic_tx(uint32_t now_ms) {
  if (!g_cfg.tx_enabled) return;
  if ((now_ms - g_last_tx_ms) < g_cfg.period_ms) return;

  /* 记录实际发送间隔的统计：用于判断"周期设为 2ms 却只发 100 帧/秒"的原因。
   * 若 gap_max 远大于 period，说明主循环两次调用之间的间隔本身就超了周期，
   * 此时 g_last_tx_ms = now_ms 会跳过所有错过的节拍（不做补偿），
   * 真实速率就被限制在"主循环能到多快"而不是 period。 */
  {
    const uint32_t gap = now_ms - g_last_tx_ms;
    /* ⚠ gap 要设上限，否则会污染统计（实测出现 gap_max=4294967281）。
     *
     * 原因：`u`/`U` 突发命令会阻塞主循环数秒（500 帧 × 3ms = 1.5s），
     * 期间周期发送被完全跳过；等回到主循环时 now_ms - g_last_tx_ms
     * 是一个"数秒"的正常差值，本不该溢出。
     * 但若更大（如多轮突发叠加、或长时间暂停后再恢复），
     * uint32 减法虽然仍正确，却会让 gap_max 变成一个巨大的天文数字，
     * 让"主循环最大间隔"这个指标彻底失去参考价值。
     *
     * 取 5000ms 为上限：它已远超正常调度抖动（实测正常值 10~30ms），
     * 又能覆盖一次 500 帧突发的阻塞时长。
     * 这个指标只用于诊断"周期被主循环拖慢"，被截断到 5s 不影响其用途。 */
    const uint32_t gap_capped = (gap > 5000U) ? 5000U : gap;
    if (gap_capped > g_tx_gap_max_ms) { g_tx_gap_max_ms = gap_capped; }
    g_tx_gap_sum_ms += gap_capped;
    g_tx_gap_cnt++;
  }

  g_last_tx_ms = now_ms;
  g_tx_seq++;

  uint8_t data[CAN_LAB_MAX_DLC];
  /* 前两字节放序号低/高位，便于肉眼与程序都能对上 */
  data[0] = (uint8_t)(g_tx_seq & 0xFF);
  data[1] = (uint8_t)((g_tx_seq >> 8) & 0xFF);
  data[2] = 0xE4;
  data[3] = 0x05;
  data[4] = 0xA5;
  data[5] = 0x5A;
  data[6] = 0xC3;
  data[7] = 0x3C;

  memcpy(g_last_tx_data, data, CAN_LAB_MAX_DLC);
  g_last_tx_dlc = CAN_LAB_MAX_DLC;
  g_pending_seq = g_tx_seq;
  g_last_tx_tick = micros();

  int rc = can_lab_send(g_cfg.tx_id, data, CAN_LAB_MAX_DLC);

  /* 抽样打印：10ms 周期下逐帧打印会超出串口带宽
   * （[tx]+[rx] 约 190 字节 / 10ms = 19KB/s > 115200 8N1 的 11.5KB/s），
   * Serial.printf 是阻塞的，会把主循环拖到约 22ms 一帧（实测只剩 44 帧/s）。
   * 每 CAN_LAB_LOG_EVERY_N 帧打一条，带宽降到 1/10。
   * **只降低打印频率，发送/接收/统计逻辑全不受影响。** */
  if ((g_tx_seq % CAN_LAB_LOG_EVERY_N) == 0U)
  {
    Serial.printf("[tx] seq=%u id=0x%03X dlc=%u data=%02X %02X %02X %02X %02X %02X %02X %02X%s\n",
                  (unsigned)g_tx_seq, (unsigned)g_cfg.tx_id, (unsigned)CAN_LAB_MAX_DLC,
                  data[0], data[1], data[2], data[3], data[4], data[5], data[6], data[7],
                  (rc == 0) ? "" : " sendfail=1");
  }
  else if (rc != 0)
  {
    /* 发送失败是异常路径，不抽样，必须每次都报 */
    Serial.printf("[tx] seq=%u SENDFAIL\n", (unsigned)g_tx_seq);
  }
}

/**
  * @brief 把接收队列排空，逐帧与最近一次发送比对。
  * @param wait_ms 队列为空时最多再等多久（毫秒）。
  *               刚发完帧时给 3ms：回环回声约 250µs 后到，主循环若不等，
  *               就会在回声到达前先跑完 drain，导致这一帧落到下一轮统计，
  *               表现为「rx 永远比 tx 少 1」（实测 rx=11 / tx=12）。
  * @note  这里不假设"第一帧就是自己刚发的"：收到什么就按序号校验什么，
  *        不匹配只计数不丢弃，避免因一次异常就把后续统计带歪。
  */
static void drain_rx(uint32_t wait_ms = 0) {
  uint32_t deadline = millis() + wait_ms;
  can_lab_frame_t f;

  while (true) {
    if (!can_lab_rx_pop(&f)) {
      /* 队列空了：若还允许等，且没超时就再等一会儿 */
      if (wait_ms && (int32_t)(deadline - millis()) > 0) {
        delay(1);
        continue;
      }
      break;
    }

    /* lat 只在"这一帧确实可能是本机回声"时才有意义：它算的是
       f.rx_us - g_last_tx_tick，即"距本机上次发送过了多久"。

       两个条件缺一不可：
         1) loop 模式 —— bus 模式下本机收不到自己的帧，收到的是对端 F103 的帧，
            与本机何时发送无关（实测打出 50~96ms 一路递减的数值，纯误导）；
         2) 帧 ID 就是本机发送 ID —— 即便是 loop 模式，总线上也会收到对端帧
            （实测 loop 下照样收到 0x101），对它算"距本机上次发送"同样是无意义的
            （实测打出 267740us），会让人以为回声延迟爆了。

       条件不满足时打 `lat=n/a` 而不是整段省略。两者对解析器是等价的（实测
       `_lat_us()` 都返回 None，网页延迟曲线都跳过该点），但 `n/a` 在原始日志里
       明确表示"此项在此模式下有意不测量"，比"字段凭空消失"更不容易被当成固件bug。 */
    char lat_buf[24];
    if (g_cfg.mode == CAN_LAB_MODE_LOOP && f.id == g_cfg.tx_id) {
      uint32_t lat_us = f.rx_us - g_last_tx_tick;
      snprintf(lat_buf, sizeof(lat_buf), " lat=%uus", (unsigned)lat_us);
    } else {
      snprintf(lat_buf, sizeof(lat_buf), " lat=n/a");
    }

    bool ok = (f.id == g_cfg.tx_id) && (f.dlc == g_last_tx_dlc);
    if (ok) {
      for (uint8_t i = 0; i < g_last_tx_dlc; i++) {
        if (f.data[i] != g_last_tx_data[i]) { ok = false; break; }
      }
    }

    /* ⚠ 真实总线（bus 模式）下本机收不到自己发的帧，ok 恒为 0 是正常的。
       这时要判断"链路通不通"，靠的是有没有收到**对端 F103**的帧。
       对端帧既不是自己的回声（match），也不是内容错误（mismatch），单独计一类，
       否则 mismatch 会被对端帧顶满、看起来像链路坏了。 */
    bool is_peer = (!ok) && (f.id == CAN_LAB_PEER_ID) && (f.dlc == CAN_LAB_MAX_DLC) &&
                   (f.data[4] == 0xA5) && (f.data[5] == 0x5A) &&
                   (f.data[6] == 0xC3) && (f.data[7] == 0x3C);

    if (is_peer) can_lab_note_peer();
    else         can_lab_note_match(ok);

    /* 自适应抽样用的总帧数（分类之后累加，与判定口径一致） */
    g_rx_total_seen++;

    /* 接收侧抽样：**自适应**，目标约 15 行/秒。
     *
     * 固定每 10 帧一条在 100 帧/秒时只占串口 13%，但到 1000 帧/秒就需要
     * 11.5KB/s 以上 —— 正好打满 115200 8N1。实测在反向压测中，
     * 1000~2000 帧/秒下 `[rx]` 把整个串口占满，导致 `[stat]` **一条都发不出来**
     * （8 秒采到 1110 条 [rx]、0 条 [stat]，行尾还被截断）。
     * `[stat]` 是判断系统健康的主数据源，绝不能被 [rx] 饿死 ——
     * 观测手段不能反过来干扰被测系统。
     * 15 行/秒 × 约 90 字节 ≈ 1.4 KB/s，占串口 12%，给 [stat] 留足空间。
     * 判定与计数在抽样之前已完成，这里只节流打印；异常帧仍逐条打印。 */
    if (is_peer || ok)
    {
      const uint32_t delta = g_rx_total_seen - g_rx_rate_base;
      uint32_t div = CAN_LAB_LOG_EVERY_N;
      if (delta > 30U) {
        const uint32_t want = delta / 15U;   /* 目标 ~15 行/秒 */
        if (want > div) { div = want; }
        if (div > 4000U) { div = 4000U; }    /* 封顶，避免永远不打 */
      }
      if ((g_rx_log_div++ % div) == 0U)
      {
        Serial.printf("[rx] seq=%u id=0x%03X ide=%u dlc=%u data=%02X %02X %02X %02X %02X %02X %02X %02X%s ok=%u%s\n",
                      (unsigned)g_pending_seq, (unsigned)f.id, (unsigned)f.ext,
                      (unsigned)f.dlc,
                      f.data[0], f.data[1], f.data[2], f.data[3],
                      f.data[4], f.data[5], f.data[6], f.data[7],
                      lat_buf, ok ? 1u : 0u,
                      is_peer ? " peer=1" : "");
      }
    }
    else
    {
      Serial.printf("[rx] seq=%u id=0x%03X ide=%u dlc=%u data=%02X %02X %02X %02X %02X %02X %02X %02X%s ok=%u%s\n",
                    (unsigned)g_pending_seq, (unsigned)f.id, (unsigned)f.ext,
                    (unsigned)f.dlc,
                    f.data[0], f.data[1], f.data[2], f.data[3],
                    f.data[4], f.data[5], f.data[6], f.data[7],
                    lat_buf, ok ? 1u : 0u,
                    is_peer ? " peer=1" : "");
    }

    /* 等到一帧后就不再多等，避免周期发送被拖慢 */
    if (wait_ms) break;
  }
}

/* ---- 命令处理 ---- */

static void handle_command(char *line) {
  /* 去空白 */
  while (*line == ' ' || *line == '\t') line++;
  int n = strlen(line);
  while (n > 0 && (line[n - 1] == '\r' || line[n - 1] == '\n' || line[n - 1] == ' ')) {
    line[--n] = '\0';
  }
  if (n == 0) return;

  Serial.printf("[cmd] echo: %s\n", line);

  char cmd = line[0];
  char *arg = line + 1;
  while (*arg == ' ') arg++;

  uint32_t v = 0;

  /* 人为改配置属于"我知道我在干什么"，顺带解除故障锁存，
     否则锁存后改配置也救不回来，体验很差。
     自动恢复路径不经过这里，所以不会误清故障。 */
  bool user_reconfig = (cmd == 'm' || cmd == 'b' || cmd == 'f');
  if (user_reconfig) can_lab_clear_fault();

  switch (cmd) {
    case 's':
      print_cfg();
      print_stat();
      break;

    case 't':
      g_cfg.tx_enabled = g_cfg.tx_enabled ? 0 : 1;
      Serial.printf("[evt] kind=tx_%s\n", g_cfg.tx_enabled ? "on" : "off");
      break;

    case 'b':
      if (parse_u32(arg, &v)) {
        int rc = can_lab_set_rate(v);
        if (rc == 0) {
          g_cfg.rate = v;
          print_cfg();
        } else {
          Serial.printf("[evt] kind=cmdfail cmd=b rc=%d\n", rc);
        }
      } else {
        Serial.println("[evt] kind=cmdusage cmd=b expect=<rate>");
      }
      break;

    case 'i':
      if (parse_u32(arg, &v) && v <= 0x7FFU) {
        g_cfg.tx_id = v;
        print_cfg();
      } else {
        Serial.println("[evt] kind=cmdusage cmd=i expect=<0..0x7FF>");
      }
      break;

    case 'p':
      /* 下限放到 1 ms：正常联调用 10 ms 就够，但做"极限帧率"测试时必须能降到 1 ms。
       * 注意 1 ms 在 500 kbit/s 下意味着 1000 帧/秒/节点，总线负载约 44%，
       * 已接近该速率下的实用上限（理论双向上限约 2000 帧/秒 ≈ 88% 负载）。 */
      if (parse_u32(arg, &v) && v >= 1 && v <= 10000) {
        g_cfg.period_ms = v;
        print_cfg();
      } else {
        Serial.println("[evt] kind=cmdusage cmd=p expect=<1..10000>");
      }
      break;

    /* v<0|1> 或 v = 切换/设置 esp_timer 周期发送
     *   v1  -> 启用定时器驱动（推荐高速率用，不受主循环阻塞影响）
     *   v0  -> 回到主循环 millis 轮询
     *   v   -> 在两者间切换
     * 注：'e' 已被"扩展帧过滤"占用，故用 'v'。 */
    case 'v':
      {
        bool want;
        if (arg[0] == '0')      { want = false; }
        else if (arg[0] == '1') { want = true;  }
        else                    { want = !g_use_tx_timer; }

        if (want) {
          const int rc = can_lab_tx_timer_start(g_cfg.tx_id, g_cfg.period_ms);
          if (rc == 0) { g_use_tx_timer = true; }
          Serial.printf("[evt] kind=txsrc src=timer on=1 rc=%d period=%ums\n",
                        rc, (unsigned)g_cfg.period_ms);
        } else {
          can_lab_tx_timer_stop();
          g_use_tx_timer = false;
          Serial.println("[evt] kind=txsrc src=loop on=0");
        }
        print_cfg();
      }
      break;

    /* w<us> = 用微秒周期启动 esp_timer 发送（测 1000 帧/秒以上）
     *   例: w500 => 2000 帧/秒;  w250 => 4000 帧/秒
     * 与 v1 的区别仅是周期单位，用于突破 1ms 下限。 */
    case 'w':
      {
        uint32_t us = 0;
        if (parse_u32(arg, &us) && us >= 100U) {
          const int rc = can_lab_tx_timer_start_us(g_cfg.tx_id, us);
          if (rc == 0) { g_use_tx_timer = true; }
          Serial.printf("[evt] kind=txsrc src=timer_us on=1 rc=%d period_us=%u\n",
                        rc, (unsigned)us);
        } else {
          Serial.println("[evt] kind=cmdusage cmd=w expect=<period_us>=100..");
        }
        print_cfg();
      }
      break;

    case 'm':
      if (strncmp(arg, "loop", 4) == 0) {
        int rc = can_lab_set_mode(CAN_LAB_MODE_LOOP);
        if (rc == 0) g_cfg.mode = CAN_LAB_MODE_LOOP;
        Serial.printf("[evt] kind=mode mode=loop rc=%d\n", rc);
        print_cfg();
      } else if (strncmp(arg, "bus", 3) == 0) {
        int rc = can_lab_set_mode(CAN_LAB_MODE_BUS);
        if (rc == 0) g_cfg.mode = CAN_LAB_MODE_BUS;
        Serial.printf("[evt] kind=mode mode=bus rc=%d\n", rc);
        print_cfg();
      } else {
        Serial.println("[evt] kind=cmdusage cmd=m expect=<loop|bus>");
      }
      break;

    case 'f': {
      /* f <id> <mask> */
      char *sp = strchr(arg, ' ');
      if (sp) {
        *sp = '\0';
        uint32_t id = 0, mask = 0;
        if (parse_u32(arg, &id) && parse_u32(sp + 1, &mask)) {
          int rc = can_lab_set_filter(id, mask);
          if (rc == 0) {
            g_cfg.filter_id = id;
            g_cfg.filter_mask = mask;
          }
          Serial.printf("[flt] id=0x%03X mask=0x%03X result=%s\n",
                        (unsigned)id, (unsigned)mask, rc == 0 ? "accept" : "fail");
        } else {
          Serial.println("[evt] kind=cmdusage cmd=f expect=<id> <mask>");
        }
      } else {
        Serial.println("[evt] kind=cmdusage cmd=f expect=<id> <mask>");
      }
      break;
    }

    case 'e': {
      /* e<0|1>  切换"接收 29 位扩展帧"模式（排障用）。
         ESP32-S3 只有一个掩码过滤器，标准帧与扩展帧不能同时全通，所以是二选一。
         切完会整节点重建，统计清零。 */
      uint32_t on = 0;
      if (parse_u32(arg, &on) && on <= 1) {
        g_cfg.accept_ext = (uint8_t)on;
        int rc = can_lab_start(&g_cfg);
        if (rc == 0) can_lab_clear_stats();
        Serial.printf("[ext] accept_ext=%u rc=%d\n", (unsigned)on, rc);
        print_cfg();
      } else {
        Serial.println("[evt] kind=cmdusage cmd=e expect=<0|1>");
      }
      break;
    }

    case 'x': {
      /* x<id>  发一帧 29 位扩展帧（dlc=0，数据全 0）。
         用途：验证接收侧到底能不能收到扩展帧。排障时"没看到扩展帧"必须能区分
         "总线上没有" 和 "本机不接受"，所以需要一个主动制造扩展帧的手段。
         特意用 dlc=0 + 全零数据，与异常帧 0x20051C3 的形态对齐。 */
      uint32_t xid = 0;
      if (parse_u32(arg, &xid) && xid <= 0x1FFFFFFFU) {
        int rc = can_lab_send_ex(xid, 1, NULL, 0);
        Serial.printf("[xtx] id=0x%08X ide=1 dlc=0 rc=%d\n", (unsigned)xid, rc);
      } else {
        Serial.println("[evt] kind=cmdusage cmd=x expect=<ext_id 0..0x1FFFFFFF>");
      }
      break;
    }

    case 'u': {
      uint32_t n = 100;
      if (parse_u32(arg, &v)) n = v;

      /* 突发测试的语义：
         突发帧内容按 k+i 递增，与周期发送的固定内容不同，若让它们走常规
         一致性校验，mismatch 必然被顶起来 —— 那是统计口径问题，不是链路坏了。
         做法：突发期间把 ring 里残留帧清掉，突发后再清一次，并且**不调用
         drain_rx()**，让这些突发帧既不参与 match 也不参与 mismatch。
         突发本身的有效性由 [burst] 的 ok/sent 以及 tx_fail 体现。 */
      drain_rx();                 /* 先处理完此前正常的周期帧 */
      can_lab_drop_rx_queue();    /* 丢掉可能残留的突发前杂帧 */

      /* 突发期间暂停周期发送：否则周期帧与突发帧混在一起，
         drop 数会被周期帧影响，[burst] 的统计也就不干净了。 */
      uint8_t saved_tx_enabled = g_cfg.tx_enabled;
      g_cfg.tx_enabled = 0;

      can_lab_burst(n, g_cfg.tx_id, &st_burst);

      g_cfg.tx_enabled = saved_tx_enabled;
      g_last_tx_ms = millis();    /* 恢复周期发送时重新计时，避免立刻补发 */

      Serial.printf("[burst] n=%u sent=%u ok=%u elapsed_ms=%u\n",
                    (unsigned)st_burst.burst_sent, (unsigned)st_burst.burst_sent,
                    (unsigned)st_burst.burst_ok, (unsigned)st_burst.burst_ms);

      /* 丢弃突发期间涌进来的回环帧，不让它们污染后续统计 */
      can_lab_drop_rx_queue();
      break;
    }

    /* ---- U<n>：阶段 5 结案专用，突发期间**保留接收队列** ----
       与 'u' 的唯一区别：**不清空接收队列**，于是接收侧对突发窗口内的帧
       都"看得见"。这样"日志里没有 0x20051C3"才构成有效的阴性证据。
       用大写 'U' 是为了不和 'u' 冲突（switch 区分大小写）。

       历史：初版时这个命令连 U5 都崩（Guru Meditation/LoadProhibited），
       排查后确认根因在 can_lab_send_ex()：帧描述符与数据都在栈上，
       而驱动异步持有指针。崩溃与本命令无关（普通 'u' 同样崩），
       已在 can_lab_send_ex() 用静态池修复（见该函数注释）。
       现在 'u' 与 'U' 都应稳定工作。 */
    case 'U': {
      uint32_t n = 500;
      if (parse_u32(arg, &v) && v > 0) n = v;

      uint8_t saved_tx_enabled = g_cfg.tx_enabled;
      g_cfg.tx_enabled = 0;

      Serial.printf("[evt] kind=burstkeep n=%u start\n", (unsigned)n);
      can_lab_burst(n, g_cfg.tx_id, &st_burst);

      g_cfg.tx_enabled = saved_tx_enabled;
      g_last_tx_ms = millis();

      Serial.printf("[burst] keep=1 n=%u sent=%u ok=%u elapsed_ms=%u\n",
                    (unsigned)st_burst.burst_sent, (unsigned)st_burst.burst_sent,
                    (unsigned)st_burst.burst_ok, (unsigned)st_burst.burst_ms);
      /* 刻意**不清队列**：让主循环按正常节奏排空并打印，
         这一窗口就是阶段 5 用来和 F103 侧逐帧比对的正本。 */
      break;
    }

    case 'r':
      can_lab_clear_stats();
      g_tx_seq = 0;
      Serial.println("[evt] kind=stats_cleared");
      print_stat();
      break;

    case 'c':
      can_lab_clear_fault();
      Serial.println("[evt] kind=cleared");
      break;

    case 'h':
      print_help();
      break;

    default:
      Serial.printf("[evt] kind=unknowncmd cmd=%c\n", cmd);
      print_help();
      break;
  }
}

/** 轮询串口，按行分发命令。 */
static void poll_serial(void) {
  while (Serial.available()) {
    int c = Serial.read();
    if (c < 0) break;
    if (c == '\n' || c == '\r') {
      if (g_line_len > 0) {
        g_line[g_line_len] = '\0';
        handle_command(g_line);
        g_line_len = 0;
      }
    } else if (g_line_len < sizeof(g_line) - 1) {
      g_line[g_line_len++] = (char)c;
    }
  }
}

/* ---- setup / loop ---- */

void setup() {
  Serial.begin(115200);
  delay(1200);

  print_boot();

  /* 默认进 BUS（真实总线）模式：本工程与 F103 节点实际接线联调，
   * LOOP 模式只用于零器件自测（无收发器、无对端时的自环）。
   * 若手上没有收发器/对端，用命令 m0 临时切回 LOOP。 */
  g_cfg.mode = CAN_LAB_MODE_BUS;
  g_cfg.rate = 500000;
  g_cfg.tx_id = CAN_LAB_DEFAULT_TX_ID;   /* 0x102，与 F103 的 0x101 区分开 */
  /* 周期与 F103 侧保持一致（CAN_APP_TX_PERIOD_MS = 10）：
   * 两端同为 10ms 才能真实比较双向收发速率与丢帧。
   * 500ms 是早期台架默认值，联调时会被 F103 的 100 帧/秒压过头。 */
  g_cfg.period_ms = 10;
  g_cfg.filter_id = 0x000;
  g_cfg.filter_mask = 0x000;   /* 全 0 = 全收 */
  g_cfg.tx_enabled = 1;

  int rc = can_lab_start(&g_cfg);
  if (rc != 0) {
    Serial.printf("[evt] kind=startfail rc=%d\n", rc);
  }

  print_cfg();
  print_help();

  g_last_tx_ms = millis();
  g_last_report_ms = millis();
}

void loop() {
  uint32_t now = millis();

  g_loop_count++;

  /* millis() 分辨率探针 */
  if (now == g_ms_prev) {
    g_ms_same_cnt++;
  } else {
    const uint32_t step = now - g_ms_prev;
    if (step < g_ms_min_step) { g_ms_min_step = step; }
    g_ms_step_cnt++;
    g_ms_prev = now;
  }

  poll_serial();

  can_lab_service(now);

  /* 通信超时日志（驱动层只置标志，打印由这里负责）。
   * 为什么限流：持续超时若每轮都打会刷爆 115200 串口，反过来拖慢主循环、
   * 让超时判断本身失真。驱动层按 CAN_LAB_TIMEOUT_REPORT_MS 限流。 */
  if (can_lab_timeout_take_log_flag() != 0) {
    can_lab_stats_t stto;
    can_lab_stats(&stto);
    Serial.printf("[to] timeout_active=%ums events=%u last=%ums max=%ums\n",
                  (unsigned)stto.timeout_active_ms,
                  (unsigned)stto.timeout_events,
                  (unsigned)stto.timeout_ms_last,
                  (unsigned)stto.timeout_ms_max);
  }

  /* 状态跳变上报 */
  can_lab_state_t st = can_lab_state();
  if (st != g_prev_state) {
    if (st == CAN_LAB_ST_BUSOFF) {
      Serial.printf("[evt] kind=busoff action=recover count=1\n");
    } else if (st == CAN_LAB_ST_LATCHED) {
      Serial.printf("[evt] kind=latched\n");
    }
    g_prev_state = st;
  }

  /* 周期发送有两种驱动方式，由 g_use_tx_timer 选择：
   *   false（默认）：主循环 millis 轮询 —— 简单，但会被串口日志阻塞，高速率下掉速
   *   true         ：esp_timer 硬件周期定时器 —— 不受主循环影响，高速率用这个
   * 两者互斥，避免同一周期发两帧。 */
  if (!g_use_tx_timer) {
    do_periodic_tx(now);
  }
  /* 发过帧就给回声一点时间再排空，否则 rx 会永远比 tx 少 1。
   *
   * 但**只在 loop 模式**才需要等：bus 模式下本机收不到自己的帧，
   * 等待毫无意义，反而把主循环拖慢（实测等待 3ms 使得主循环只剩 ~400 次/秒，
   * 而 1ms 发送周期需要 ≥1000 次/秒——直接导致高速率档位发不出去）。
   * bus 模式用 0 等待，把循环跑满。 */
  drain_rx((g_cfg.mode == CAN_LAB_MODE_LOOP) ? 3u : 0u);

  /* 周期统计。先排空再打印，保证 stat 里的 rx/match 是当前最新的。 */
  if ((now - g_last_report_ms) >= 2000) {
    g_last_report_ms = now;
    drain_rx();
    print_stat();
  }
}