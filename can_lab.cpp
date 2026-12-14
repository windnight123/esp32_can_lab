/**
  ******************************************************************************
  * @file    can_lab.cpp
  * @brief   ESP32-S3 TWAI 驱动层实现。
  ******************************************************************************
  * 五个关键设计决定（每个都是被实测逼出来的，不是想当然）：
  *
  * ① **必须用新 esp_twai 组件，不能用 driver/twai。**
  *    旧 API 的 twai_mode_t 只有 NORMAL/NO_ACK/LISTEN_ONLY。实测 NO_ACK 下
  *    transmit 返回 OK、tec=0、无总线错误，但 receive 永远超时 —— 控制器
  *    不会接收自己发出的帧。回环能力只存在于新组件的 enable_loopback。
  *
  * ② **self_test 与 loopback 必须成对开启。**
  *    单独 loopback：没有节点应答 ACK，控制器反复重发并报错
  *                   （实测 error 回调 794 次、bus_err 242、tec 打到 128）。
  *    单独 self_test：发送成功但收不到（实测 rx 收不到、tx_done=1）。
  *    两者同开：一次发送即自收成功，内容完全一致，error 回调 0 次。
  *
  * ③ **接收只能在 rx_done 回调里做。**
  *    新驱动用 _node_parse_rx() 强制检查调用上下文，在主循环里调
  *    twai_node_receive_from_isr() 会直接返回 ESP_ERR_INVALID_STATE
  *    （实测报 "rx can only called in `rx_done` callback"）。
  *    所以本层的模型是：中断里把帧拷进软件环形队列，主循环慢慢取。
  *
  * ④ **过滤器必须在 enable 之前配置。**
  *    实测在 enable 之后调 twai_node_config_mask_filter() 返回
  *    ESP_ERR_INVALID_STATE（"filter config must do when node stopped"）。
  *    顺序固定为：new_node → config_filter → register_callbacks → enable。
  *
  * ⑤ **改配置一律"整节点重建"。**
  *    波特率/过滤器/模式在硬件上都属于只能在 stopped 状态改的东西。
  *    与其记住哪些能热改，不如统一 stop→delete→new→enable，行为可预测。
  *    代价是重建瞬间会丢帧，这在"改配置"这种人工操作下可接受。
  ******************************************************************************
  */

#include "can_lab.h"

#include <Arduino.h>
#include <string.h>
#include "esp_timer.h"   /* micros() */

#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "freertos/FreeRTOS.h"

/* ---- 模块内部状态 ---- */

static twai_node_handle_t s_node = NULL;
static volatile bool      s_started = false;

static can_lab_cfg_t   s_cfg;
static can_lab_stats_t s_stats;

static can_lab_state_t    s_state = CAN_LAB_ST_STOPPED;
static can_lab_sup_state_t s_sup  = CAN_LAB_SUP_RUN;

/* 软件接收队列：中断写 head，主循环写 tail */
static can_lab_frame_t s_rxq[CAN_LAB_RX_QUEUE_LEN];
static volatile uint32_t s_rx_head = 0;
static volatile uint32_t s_rx_tail = 0;

/* 错误监督用的时间戳与边沿标记 */
static uint32_t s_last_recover_ms = 0;
static uint32_t s_last_busoff_ms  = 0;
static uint32_t s_flap_count      = 0;
static bool     s_in_busoff       = false;  /**< 已在 bus-off 中（用于边沿计数，避免刷屏） */

/* 统计只由中断写这几个，其余由主循环写。
   中断与主循环绝不写同一个字段，避免非原子复合写撕出半个结构。 */
static volatile uint32_t s_isr_rx_frames  = 0;
static volatile uint32_t s_isr_rx_dropped = 0;
static volatile uint32_t s_isr_tx_fail    = 0;
static volatile uint32_t s_isr_bus_err    = 0;

/* ---- 通信超时监视状态（与 f103 工程同思路，便于两端对数） -----------------
 * 与错误监督器正交：这里只管"多久没收到帧"，不碰 bus-off/恢复逻辑。
 * 分开的原因：对端不发帧 ≠ 总线坏了，混在一起会掩盖真实原因。
 * ------------------------------------------------------------------------- */
static volatile uint32_t g_rx_last_tick_ms = 0;  /**< 中断里记录的最近收帧时刻 */
static uint32_t s_timeout_active   = 0;          /**< 1 = 当前处于超时状态 */
static uint32_t s_timeout_start_ms = 0;          /**< 本轮超时开始时刻 */
static uint32_t s_timeout_log_ms   = 0;          /**< 上次超时日志时刻（限流） */
static volatile uint32_t s_timeout_log_due = 0;  /**< 1 = 该打日志了，由上层取走 */

/* ---- 前向声明 ---- */
static void reset_queues(void);
static void can_lab_timeout_service(uint32_t now_ms);

/* ---- 中断回调 ---- */

/**
  * @brief rx_done：唯一允许取帧的地方。
  * @note  只做拷贝与索引推进，不打印、不分配、不阻塞。
  *
  * 缓冲区必须按**驱动可能写入的最大长度**给足，不能按 CAN_LAB_MAX_DLC(8) 给：
  * esp_twai 支持 FD 帧（最长 64 字节），驱动依据帧头 dlc 决定写多少。
  * 原先这里给 buf[8]，压力测试（u 500）在短时间内连续收帧时触发了
  * LoadProhibited 崩溃（EXCVADDR=0xc3，栈被写坏），就是缓冲区不足所致。
  * 现在给满 64 字节，再按本工程实际使用的 8 字节截断拷贝。
  */
static bool IRAM_ATTR on_rx_done(twai_node_handle_t node,
                                 const twai_rx_done_event_data_t *edata,
                                 void *user_ctx) {
  /* 用 static 而非栈上：ISR 里省栈，且长度按 FD 上限给足 */
  static uint8_t s_isr_buf[64];
  twai_frame_t rx = {};
  rx.buffer = s_isr_buf;
  rx.buffer_len = sizeof(s_isr_buf);

  if (twai_node_receive_from_isr(node, &rx) != ESP_OK) {
    return false;
  }

  uint32_t head = s_rx_head;
  uint32_t next = (head + 1U) % CAN_LAB_RX_QUEUE_LEN;

  if (next == s_rx_tail) {
    /* 队列满：丢新帧而不是覆盖最旧帧，保证主循环看到的是连续历史。
       丢弃计数单独累加，能与"硬件溢出"区分开。 */
    s_isr_rx_dropped = s_isr_rx_dropped + 1U;
    return false;
  }

  can_lab_frame_t *slot = &s_rxq[head];
  slot->id    = rx.header.id;
  slot->ext   = rx.header.ide ? 1 : 0;
  slot->dlc   = (rx.header.dlc > CAN_LAB_MAX_DLC) ? CAN_LAB_MAX_DLC : (uint8_t)rx.header.dlc;
  /* 时间戳必须在中断里打：主循环排空队列的时刻会被 [stat] 打印拖后十几毫秒，
     用它算延迟会把「真实 250µs」报成「假的 11ms」。 */
  slot->rx_us   = micros();
  slot->tick_ms = millis();
  memset(slot->data, 0, CAN_LAB_MAX_DLC);

  /* 三重取小：帧头 dlc、驱动实际回报长度、本地缓冲上限 */
  uint8_t n = slot->dlc;
  if (rx.buffer_len < n) n = (uint8_t)rx.buffer_len;
  if (n > sizeof(s_isr_buf)) n = sizeof(s_isr_buf);
  for (uint8_t i = 0; i < n; i++) slot->data[i] = s_isr_buf[i];

  s_rx_head = next;
  s_isr_rx_frames = s_isr_rx_frames + 1U;

  /* 记录"最近一次收到帧"的时刻，供通信超时监视使用。
   *
   * ⚠ 用 esp_timer_get_time()（ISR 安全、单调），**不能用 millis()**：
   *   millis() 在 ISR 里可能拿到陈旧值，会让时间戳停滞、超时误报。
   *
   * ⚠ 但只靠这里赋值不够：本函数在**队列满时会提前 return**（上面那条分支），
   *   那一次收帧就记不到时间戳。若突发期间队列持续满，时间戳会长时间不更新，
   *   超时计数仍然会误报。
   *   因此 can_lab_timeout_service() 里还要用"中断累计帧数是否变化"做兜底 ——
   *   只要 s_isr_rx_frames 变了，就说明总线上有帧到达，应当重置超时计时。 */
  g_rx_last_tick_ms = (uint32_t)(esp_timer_get_time() / 1000LL);

  return false;
}

static bool IRAM_ATTR on_tx_done(twai_node_handle_t node,
                                 const twai_tx_done_event_data_t *edata,
                                 void *user_ctx) {
  /* 中断上下文不能直接改 s_stats：主循环同时也在写同一个结构（读统计、
     清零、重建节点），非原子的复合写会撕出半个结构，实测表现为
     u 500 压力下 LoadProhibited 崩溃。这里只累加一个独立的 volatile 计数，
     由 can_lab_stats() 在主循环侧合并。 */
  if (edata && !edata->is_tx_success) {
    s_isr_tx_fail = s_isr_tx_fail + 1U;
  }
  return false;
}

static bool IRAM_ATTR on_error(twai_node_handle_t node,
                              const twai_error_event_data_t *edata,
                              void *user_ctx) {
  /* 同理：总线错误只在中 interrupt 侧累加独立计数，
     不在中断里碰 s_stats（见 on_tx_done 的说明）。 */
  s_isr_bus_err = s_isr_bus_err + 1U;
  return false;
}

static bool IRAM_ATTR on_state_change(twai_node_handle_t node,
                                     const twai_state_change_event_data_t *edata,
                                     void *user_ctx) {
  return false;
}

/* ---- 内部辅助 ---- */

static void reset_queues(void) {
  s_rx_head = 0;
  s_rx_tail = 0;
}

/** 由模式推导 flags。LOOP 必须 self_test 与 loopback 同时为 1（见文件头 ②）。 */
static void mode_to_flags(can_lab_mode_t mode, bool *self_test, bool *loopback) {
  if (mode == CAN_LAB_MODE_LOOP) {
    *self_test = true;
    *loopback  = true;
  } else {
    *self_test = false;
    *loopback  = false;
  }
}

/* ---- 生命周期 ---- */

void can_lab_stop(void) {
  if (s_node) {
    twai_node_disable(s_node);
    twai_node_delete(s_node);
    s_node = NULL;
  }
  s_started = false;
  s_state = CAN_LAB_ST_STOPPED;
}

int can_lab_start(const can_lab_cfg_t *cfg) {
  if (!cfg) return -1;

  /* 整节点重建（见文件头 ⑤） */
  can_lab_stop();
  reset_queues();

  s_cfg = *cfg;

  bool self_test = false, loopback = false;
  mode_to_flags(s_cfg.mode, &self_test, &loopback);

  twai_onchip_node_config_t ncfg = {};
  ncfg.io_cfg.tx = (gpio_num_t)CAN_LAB_TX_GPIO;
  ncfg.io_cfg.rx = (gpio_num_t)CAN_LAB_RX_GPIO;
  ncfg.io_cfg.quanta_clk_out = (gpio_num_t)-1;
  ncfg.io_cfg.bus_off_indicator = (gpio_num_t)-1;
  ncfg.bit_timing.bitrate = s_cfg.rate;
  ncfg.tx_queue_depth = 16;
  ncfg.fail_retry_cnt = -1;          /* 失败无限重试（与 bxCAN 的 NART 关闭等价） */
  ncfg.intr_priority = 0;
  ncfg.flags.enable_self_test = self_test ? 1 : 0;
  ncfg.flags.enable_loopback  = loopback ? 1 : 0;

  esp_err_t err = twai_new_node_onchip(&ncfg, &s_node);
  if (err != ESP_OK || s_node == NULL) {
    s_node = NULL;
    return -1;
  }

  /* 顺序关键：过滤器 -> 回调 -> enable（见文件头 ④） */

  /* 只配一个掩码过滤器：实测 ESP32-S3 上 `filter_id=1` 会直接报
     `Invalid mask filter id 1` 并让整个节点启动失败（rc=-2），
     所以"标准帧 + 扩展帧各配一个"这条路走不通。

     ⚠ 关于 is_ext 的实际行为（实测结论，勿凭直觉改）：
     `hal/twai_types.h` 里 mask 的语义是 "1 = match bit, 0 = any bit"。
     默认配置 mask=0 表示"任意位都匹配"，即全通。此时 is_ext 这个位**不参与筛选**，
     扩展帧照样能进接收队列 —— 实测 accept_ext=0（is_ext=false、mask=0）下，
     发 0x12345 / 0x1ABCDEF / 0x20051C3 三个扩展帧全部被正常接收。

     所以"扩展帧进不了队列"是**错误**的推断。真正缺的只是日志可观测性：
     原先 [rx] 不打印 ide，扩展帧和标准帧在日志里长得一模一样，无法区分。
     那才是"ESP32 侧看不到扩展帧"的真正原因（现已修复：加了 ide= 字段）。

     accept_ext 这个开关保留下来，是因为它在 mask 非零时确实能区分标准/扩展；
     当前默认 0（沿用既有标准帧过滤配置）。 */
  twai_mask_filter_config_t mf = {};
  if (s_cfg.accept_ext) {
    mf.id   = 0;
    mf.mask = 0;              /* 全 0 = 全收 */
    mf.is_ext = true;
  } else {
    mf.id   = s_cfg.filter_id;
    mf.mask = s_cfg.filter_mask;
    mf.is_ext = false;
  }
  mf.dual_filter = false;
  err = twai_node_config_mask_filter(s_node, 0, &mf);
  if (err != ESP_OK) {
    twai_node_delete(s_node);
    s_node = NULL;
    return -2;
  }

  twai_event_callbacks_t cbs = {};
  cbs.on_rx_done      = on_rx_done;
  cbs.on_tx_done      = on_tx_done;
  cbs.on_error        = on_error;
  cbs.on_state_change = on_state_change;
  err = twai_node_register_event_callbacks(s_node, &cbs, NULL);
  if (err != ESP_OK) {
    twai_node_delete(s_node);
    s_node = NULL;
    return -3;
  }

  err = twai_node_enable(s_node);
  if (err != ESP_OK) {
    twai_node_delete(s_node);
    s_node = NULL;
    return -4;
  }

  s_started = true;
  s_state = CAN_LAB_ST_RUN;
  s_sup = CAN_LAB_SUP_RUN;

  /* 初始化"最近收帧时刻"为当前时间。
   *
   * 为什么必须显式初始化（实测踩过）：g_rx_last_tick_ms 默认 0，
   * 而 millis() 在启动几秒后已是几千。若不初始化，第一次超时判定会算出
   * "since_rx = 当前millis - 0 = 几千"，**上电瞬间就误报一次超时**。
   * 本工程实测到 to=47、to_ms=2001 这种假超时，正是这个原因。
   * 同时清零超时内部状态，让每次 can_lab_start()（含 bus-off 恢复）都从干净状态开始。 */
  g_rx_last_tick_ms  = (uint32_t)(esp_timer_get_time() / 1000LL);
  s_timeout_active   = 0;
  s_timeout_start_ms = 0;
  s_timeout_log_ms   = g_rx_last_tick_ms;

  /* 注意：这里**不动** s_stats.fault_latched / s_flap_count / s_last_busoff_ms /
     s_in_busoff。原因：can_lab_service() 的自动恢复也是走 can_lab_start()，
     若在这里清零，flap 计数永远归零 -> 永远达不到锁存阈值 -> 故障时无限重建。
     用户主动改配置时若也想清故障，由上层显式调 can_lab_clear_fault()。 */
  return 0;
}

bool can_lab_is_started(void) { return s_started; }

/* ---- 收发 ---- */

int can_lab_send(uint32_t std_id, const uint8_t *data, uint8_t dlc) {
  return can_lab_send_ex(std_id, 0, data, dlc);
}

/* 发送描述符 + 数据缓冲区池。
 *
 * ⚠ 为什么必须**同时**把描述符与数据都放进静态池：
 *
 * 崩溃：`u` 命令触发 LoadProhibited（EXCVADDR=0x0，A2=0x0），
 * 栈：twai_ll_format_frame_buffer <- _node_start_trans <- _node_isr_main。
 * 即驱动在**发送中断里**格式化帧时，拿到的帧描述符/data 为 NULL。
 *
 * 根因：`twai_node_transmit()` 只是把帧入队就返回，真正取数据在发送中断里做。
 * 若驱动保存的是**指针**而非拷贝，调用方栈上的 `twai_frame_t tx` 与
 * `uint8_t buf[]` 在函数返回后即失效。
 *
 * 四个逐步逼近的实测证据（前三者都无效，说明改的不对位置）：
 *   ① 只把 data 缓冲改成 static（描述符仍在栈上）→ 无效，甚至更糟（6/6 崩）；
 *   ② fail_retry_cnt 从 -1 改成 3 或 0 → 无效；
 *   ③ 帧间加 delay(1)/delay(3) → 只是改变概率，不解决问题（曾误判为"需要减速"，见 can_lab_burst）；
 *   ④ 而 u1 从不崩、u2 必崩 —— 第二帧调用复用了同一段栈，
 *      正好把第一帧的描述符写坏。这与"驱动持有栈指针"完全吻合。
 *
 * 因此本池**同时**提供描述符(twai_frame_t)与数据(uint8_t[8])各一份，
 * 二者都在静态区，生命周期覆盖驱动的异步消费窗口。
 *
 * 槽位数取 32 > tx_queue_depth(16)，留一倍余量；轮转复用，
 * 转满一圈时最老的帧早已发出，不会覆盖仍在队列中的帧。
 */
#define CAN_LAB_TX_BUF_SLOTS 32

static twai_frame_t s_tx_desc_pool[CAN_LAB_TX_BUF_SLOTS];
static uint8_t      s_tx_data_pool[CAN_LAB_TX_BUF_SLOTS][CAN_LAB_MAX_DLC];
static uint32_t     s_tx_pool_idx = 0;

int can_lab_send_ex(uint32_t id, uint8_t ext, const uint8_t *data, uint8_t dlc) {
  if (!s_started || !s_node) return -1;
  if (dlc > CAN_LAB_MAX_DLC) return -2;
  if (!ext && id > 0x7FFU) return -4;
  if (ext && id > 0x1FFFFFFFU) return -4;

  s_stats.tx_requested++;

  /* 取一组独立槽位（轮转）：描述符与数据都在静态区，互不覆盖 */
  const uint32_t slot = s_tx_pool_idx;
  s_tx_pool_idx = (s_tx_pool_idx + 1U) % CAN_LAB_TX_BUF_SLOTS;

  uint8_t *data_slot = s_tx_data_pool[slot];
  twai_frame_t *txp = &s_tx_desc_pool[slot];

  memset(data_slot, 0, CAN_LAB_MAX_DLC);
  if (data && dlc) memcpy(data_slot, data, dlc);

  memset(txp, 0, sizeof(*txp));
  txp->header.id  = id;
  txp->header.dlc = dlc;
  txp->header.ide = ext ? 1 : 0;
  txp->header.rtr = 0;
  txp->buffer = data_slot;
  txp->buffer_len = dlc;

  /* ---- 发送耗时与"幽灵成功"探测 ----
   * 关注 twai_node_transmit 的**耗时**：若大量调用以 ~0µs 返回 ESP_OK，
   * 说明帧只是进了软件/驱动队列、并未真正上总线（"幽灵成功"）。
   * 一次真实发送在 500kbps 下 8 字节帧约 222µs，即便驱动层异步返回也要几 µs。 */
  const uint32_t t0 = micros();
  esp_err_t err = twai_node_transmit(s_node, txp, 100);
  const uint32_t dt = micros() - t0;

  if (dt > s_stats.tx_us_max) { s_stats.tx_us_max = dt; }
  if (dt == 0U)               { s_stats.tx_us_zero++; }   /* 0µs 返回：可疑 */

  if (err == ESP_OK) {
    s_stats.tx_ok++;
    return 0;
  }
  s_stats.tx_fail++;
  s_stats.tx_err_last = (int32_t)err;
  return -3;
}

uint8_t can_lab_rx_pop(can_lab_frame_t *frame) {
  if (!frame) return 0;
  uint32_t tail = s_rx_tail;
  if (tail == s_rx_head) return 0;   /* 空 */

  *frame = s_rxq[tail];
  s_rx_tail = (tail + 1U) % CAN_LAB_RX_QUEUE_LEN;
  return 1;
}

/* ---- 配置 ---- */

int can_lab_set_rate(uint32_t rate) {
  if (rate < CAN_LAB_RATE_MIN || rate > CAN_LAB_RATE_MAX) return -1;
  can_lab_cfg_t c = s_cfg;
  c.rate = rate;
  return can_lab_start(&c);
}

int can_lab_set_filter(uint32_t id, uint32_t mask) {
  if (id > 0x7FFU) return -1;
  can_lab_cfg_t c = s_cfg;
  c.filter_id = id;
  c.filter_mask = mask;
  return can_lab_start(&c);
}

int can_lab_set_mode(can_lab_mode_t mode) {
  can_lab_cfg_t c = s_cfg;
  c.mode = mode;
  return can_lab_start(&c);
}

void can_lab_get_cfg(can_lab_cfg_t *out) {
  if (out) *out = s_cfg;
}

void can_lab_stats(can_lab_stats_t *out) {
  if (!out) return;
  *out = s_stats;
  /* 把中断侧计数并进来，保证上层看到的是完整数字 */
  out->rx_frames  = s_isr_rx_frames;
  out->rx_dropped = s_isr_rx_dropped;
  out->tx_fail   += s_isr_tx_fail;
  if (s_isr_bus_err > out->bus_err) out->bus_err = s_isr_bus_err;
}

void can_lab_clear_stats(void) {
  uint32_t latched = s_stats.fault_latched;
  memset(&s_stats, 0, sizeof(s_stats));
  s_stats.fault_latched = latched;   /* 清统计不动锁存 */
  s_isr_rx_frames = 0;
  s_isr_rx_dropped = 0;
  s_isr_tx_fail = 0;
  s_isr_bus_err = 0;

  /* 超时的内部状态也要一起重置，否则统计已清零、内部仍认为"处于超时中"，
   * 下一轮会立刻再补一次 timeout_events++，表现为"清完统计立刻又冒出 to=1"。
   * 同时把"最近收帧时刻"对齐到当前，避免清零瞬间因历史时间差立刻判超时。 */
  s_timeout_active   = 0;
  s_timeout_start_ms = 0;
  s_timeout_log_ms   = (uint32_t)(esp_timer_get_time() / 1000LL);
  g_rx_last_tick_ms  = s_timeout_log_ms;
  s_timeout_log_due  = 0;

  reset_queues();
}

void can_lab_refresh_status(void) {
  if (!s_started || !s_node) {
    s_state = CAN_LAB_ST_STOPPED;
    return;
  }
  twai_node_status_t st = {};
  twai_node_record_t rec = {};
  if (twai_node_get_info(s_node, &st, &rec) == ESP_OK) {
    s_stats.tec = st.tx_error_count;
    s_stats.rec = st.rx_error_count;
    s_stats.bus_err = rec.bus_err_num;

    /* 状态映射。这里刻意不把 WARNING/PASSIVE 都并进 RUN：
       bus 模式无对端时，实测 tec 会稳定在 128（error-passive）且 bus_err 疯涨，
       若仍报 RUN，上层看到的就是「一切正常」——而实际上总线根本不通。
       因此 TEC/REC 越限时如实标成 BUSOFF，让监督器与网页都能看见。 */
    switch (st.state) {
      case TWAI_ERROR_ACTIVE:
        if (s_sup == CAN_LAB_SUP_LATCHED) s_state = CAN_LAB_ST_LATCHED;
        else if (s_sup == CAN_LAB_SUP_RECOVERING) s_state = CAN_LAB_ST_RECOVERING;
        else s_state = CAN_LAB_ST_RUN;
        break;

      case TWAI_ERROR_WARNING:
      case TWAI_ERROR_PASSIVE:
        /* 错误计数器越限：总线质量有问题，不能算 RUN */
        s_state = (s_sup == CAN_LAB_SUP_LATCHED) ? CAN_LAB_ST_LATCHED : CAN_LAB_ST_BUSOFF;
        break;

      case TWAI_ERROR_BUS_OFF:
        s_state = (s_sup == CAN_LAB_SUP_LATCHED) ? CAN_LAB_ST_LATCHED : CAN_LAB_ST_BUSOFF;
        break;

      default:
        s_state = CAN_LAB_ST_STOPPED;
        break;
    }
  }
}

can_lab_state_t can_lab_state(void) { return s_state; }
can_lab_sup_state_t can_lab_sup_state(void) { return s_sup; }

void can_lab_note_match(bool ok) {
  if (ok) s_stats.match++;
  else    s_stats.rx_mismatch++;
}

void can_lab_note_peer(void) {
  s_stats.rx_peer++;
}

uint32_t can_lab_queue_depth(void) {
  uint32_t h = s_rx_head, t = s_rx_tail;
  /* 环形队列占用 = (head - tail + LEN) % LEN */
  return (h + CAN_LAB_RX_QUEUE_LEN - t) % CAN_LAB_RX_QUEUE_LEN;
}

uint32_t can_lab_queue_capacity(void) { return CAN_LAB_RX_QUEUE_LEN; }

void can_lab_drop_rx_queue(void) {
  /* 直接把 tail 追到 head，等价于一次性丢弃所有待取帧。
     单写者（主循环）改 tail，中断只改 head，这里是安全的。 */
  s_rx_tail = s_rx_head;
}

/* ---- 通信超时监视 ---------------------------------------------------------
 * 语义：统计"连续多久没收到任何帧"。与 f103 工程保持一致。
 *
 * 为什么只计数、不自动处置：
 *   对端不发帧 ≠ 总线故障。此时自动重建节点会打断本来正常的通信
 *   （例如对端只是暂停发送、或正在做只发不收的压测），
 *   还会与既有的 bus-off 恢复链产生竞态。
 *   处置策略属于上层业务决策，本层只如实上报。
 *
 * 边沿计数：0→1 时才 timeout_events++，否则每轮都加就失去意义。
 * ------------------------------------------------------------------------- */
static void can_lab_timeout_service(uint32_t now_ms)
{
  /* 节点尚未启动时不做超时判定。
   * 原因：从计时开始到 can_lab_start() 之间有一段启动窗口
   * （Wi-Fi/串口初始化、节点创建），此时还没开始收帧，
   * 若不跳过就会在上电瞬间误报一次超时。 */
  if (!s_started) return;

  /* ⚠ 时间基准必须与中断里记录 g_rx_last_tick_ms 时**完全一致**。
   *
   * 踩过的坑：中断里用 millis() 记时间戳，而这里用主循环传进来的 now_ms。
   * 两者在 ESP32 上并非同一个采样点（ISR 里的 millis() 可能拿到陈旧值），
   * 导致 since_rx 被算成远超实际的值 —— 表现为"链路完全正常，
   * 但 to 每隔 2 秒就 +1、to_ms 恒为 2000 左右"的假超时。
   *
   * 现在两处统一用 esp_timer_get_time()/1000（ISR 安全、单调、µs 精度），
   * 不再依赖外部传入的 now_ms，从根上消除混用。 */
  const uint32_t now_t = (uint32_t)(esp_timer_get_time() / 1000LL);

  /* ---- 兜底：用"中断累计帧数是否变化"判定总线上有没有帧 ----------------
   * 为什么需要它：on_rx_done() 在**队列满时会提前 return**，
   *   那一次收帧就记不到 g_rx_last_tick_ms。若突发期间队列长期满，
   *   时间戳会长时间不更新 → 误报超时。
   *   只要 s_isr_rx_frames 变了就说明确实收到了帧，直接刷新时间戳。
   *
   * 这个兜底是"以事实为准"：帧数增长比任何时间戳都更能证明链路是通的。 */
  {
    static uint32_t s_last_seen_frames = 0;
    const uint32_t frames_now = s_isr_rx_frames;
    if (frames_now != s_last_seen_frames) {
      s_last_seen_frames = frames_now;
      g_rx_last_tick_ms  = now_t;
    }
  }

  const uint32_t since_rx = now_t - g_rx_last_tick_ms;

  if (since_rx < CAN_LAB_TIMEOUT_MS) {
    if (s_timeout_active) {
      const uint32_t lasted = now_t - s_timeout_start_ms;
      s_stats.timeout_ms_last = lasted;
      if (lasted > s_stats.timeout_ms_max) {
        s_stats.timeout_ms_max = lasted;
      }
      s_stats.timeout_active_ms = 0;
      s_timeout_active = 0;
    }
    return;
  }

  s_stats.timeout_active_ms = since_rx;

  if (!s_timeout_active) {
    s_timeout_active   = 1;
    s_timeout_start_ms = now_t - CAN_LAB_TIMEOUT_MS;
    s_timeout_log_ms   = now_t;
    s_stats.timeout_events++;
    return;
  }

  /* 持续超时：按 CAN_LAB_TIMEOUT_REPORT_MS 限流置标志，打印由 .ino 负责 */
  if ((now_t - s_timeout_log_ms) >= CAN_LAB_TIMEOUT_REPORT_MS) {
    s_timeout_log_ms = now_t;
    s_timeout_log_due = 1;
  }
}

/* 取走"该打超时日志"的标志（读后清零）。驱动层不直接打印，保持与串口解耦。 */
uint8_t can_lab_timeout_take_log_flag(void) {
  const uint8_t due = (uint8_t)s_timeout_log_due;
  s_timeout_log_due = 0;
  return due;
}

/* ---- 错误恢复 ---- */

void can_lab_service(uint32_t now_ms) {
  can_lab_refresh_status();

  /* 通信超时监视放在最前面，且**不受下面 LATCHED 提前返回的影响**：
   * 锁存后链路必然也收不到帧，若因锁存而跳过超时统计，
   * 反而会丢掉"锁存期间失联多久"这个有用信息。 */
  can_lab_timeout_service(now_ms);

  if (!s_started || s_sup == CAN_LAB_SUP_LATCHED) return;

  /* LOOP 模式有自应答，正常情况下不会 bus-off；
     若真的进了 bus-off（例如把过滤器配成收不到、或硬件异常），
     仍然按同一套逻辑处理，行为一致。 */
  if (s_state == CAN_LAB_ST_BUSOFF) {
    /* busoff_events 是**边沿计数**：只在"从非 bus-off 进入 bus-off"时 +1，
       不是在 bus-off 期间每轮都 +1。原先每轮都加会导致网页事件面板被刷屏。 */
    if (!s_in_busoff) {
      s_in_busoff = true;
      s_stats.busoff_events++;

      /* flap 计数：距上次 bus-off 超过窗口就重新开始计 */
      if (s_last_busoff_ms != 0 &&
          (now_ms - s_last_busoff_ms) > CAN_LAB_FLAP_WINDOW_MS) {
        s_flap_count = 0;
      }
      s_last_busoff_ms = now_ms;
      s_flap_count++;
    }

    if (s_flap_count >= CAN_LAB_FLAP_LIMIT) {
      s_sup = CAN_LAB_SUP_LATCHED;
      s_stats.fault_latched = 1;
      s_state = CAN_LAB_ST_LATCHED;
      return;
    }

    if ((now_ms - s_last_recover_ms) >= CAN_LAB_RECOVER_COOLDOWN_MS) {
      s_last_recover_ms = now_ms;
      s_sup = CAN_LAB_SUP_RECOVERING;

      /* 重建节点是最可靠的恢复手段（等价于 f103 的 Stop->Start）。
         注意：can_lab_start() 内部会重置 s_flap_count/s_in_busoff，
         所以这里先备份再恢复，否则 flap 计数永远归零、永远锁存不了。 */
      uint32_t keep_flap = s_flap_count;
      uint32_t keep_last = s_last_busoff_ms;

      can_lab_cfg_t c = s_cfg;
      if (can_lab_start(&c) == 0) {
        s_stats.recoveries++;
        s_sup = CAN_LAB_SUP_RUN;
      } else {
        s_sup = CAN_LAB_SUP_RECOVERING;
      }

      /* 恢复计数与时间戳跨重建保留 */
      s_flap_count = keep_flap;
      s_last_busoff_ms = keep_last;
      s_in_busoff = false;   /* 重建后重新观察是否是新的 bus-off 边沿 */
    }
  } else {
    if (s_sup == CAN_LAB_SUP_RECOVERING) s_sup = CAN_LAB_SUP_RUN;
    s_in_busoff = false;
    /* 离开 bus-off 后，超过一个窗口无复发才清 flap 计数 */
    if (s_last_busoff_ms != 0 &&
        (now_ms - s_last_busoff_ms) > CAN_LAB_FLAP_WINDOW_MS) {
      s_flap_count = 0;
      s_last_busoff_ms = 0;
    }
  }
}

void can_lab_clear_fault(void) {
  s_stats.fault_latched = 0;
  s_sup = CAN_LAB_SUP_RUN;
  s_flap_count = 0;
  s_last_busoff_ms = 0;
  s_in_busoff = false;
  can_lab_refresh_status();
}

/* ---- 压力测试 ---- */

void can_lab_burst(uint32_t n, uint32_t tx_id, can_lab_stats_t *out) {
  if (n > 2000) n = 2000;   /* 别把主循环卡太久 */

  uint32_t t0 = millis();
  uint32_t ok = 0;
  uint8_t data[CAN_LAB_MAX_DLC];

  /* 裸循环连发即可 —— **不需要**帧间 delay。
   *
   * 曾经的错误结论（已纠正，勿再引入 delay）：
   *   修 `u` 崩溃时先试过 delay(1)/delay(3)，观察到"部分有效"，
   *   于是误判为"驱动中断来不及消费，需要减速"，并保留了 delay(3)。
   *   但那是**在静态池修复之前**做的观察 —— 当时根因还在，delay 只是
   *   把崩溃概率改小，并不能解决；反过来又掩盖了真正的修复是否有效。
   *
   * 真正的根因是发送帧的**生命周期**，不是速率：
   *   `twai_node_transmit()` 只做入队，驱动在**发送中断**里才逐字节读数据
   *   （twai_ll_format_frame_buffer）。若 `twai_frame_t` 与数据缓冲在栈上，
   *   函数返回后即成野指针 → LoadProhibited（EXCVADDR=0）。
   *   u1 不崩、u2 必崩，正是"第二帧复用同一段栈写坏第一帧描述符"。
   *   把描述符与数据一起移入静态池（见 can_lab_send_ex）后彻底解决。
   *
   * 验证（2026-11-05，静态池 + 无 delay）：
   *   u2/u5/u20/u50/u100/u200/u500 全部通过；
   *   u500 连续 8 次零崩溃，每次稳定 114~115 ms（即历史的高速突发速率）。
   *
   * 因此这里**刻意不加任何 delay**：不加才能保持 500 帧约 115 ms 的突发强度，
   * 这正是复现"F103 软件队列饱和"场景所必需的（历史异常帧只在该条件下出现）。
   * 若将来再次出现崩溃，请先确认 can_lab_send_ex() 的静态池还在，
   * 而不是回头去加 delay 掩盖问题。
   */
  for (uint32_t k = 0; k < n; k++) {
    for (uint8_t i = 0; i < CAN_LAB_MAX_DLC; i++) {
      data[i] = (uint8_t)(k + i);
    }
    if (can_lab_send(tx_id, data, CAN_LAB_MAX_DLC) == 0) ok++;
  }

  uint32_t dt = millis() - t0;
  s_stats.burst_sent = n;
  s_stats.burst_ok = ok;
  s_stats.burst_ms = dt;

  if (out) *out = s_stats;
}

/* ============================================================================
 * esp_timer 周期发送（方案 A）
 * ============================================================================
 * 为什么需要它：
 *   原先发送由主循环的 millis() 轮询驱动，实测主循环最坏间隔 gap_max 达 30ms
 *   （串口日志阻塞），于是"周期设 2ms"实际只能跑出约 124 帧/秒。
 *   把发送交给 esp_timer 的**硬件周期定时器**后，触发不再依赖主循环轮次。
 *
 * 为什么用任务派发（ESP_TIMER_TASK）而不是 ESP_TIMER_ISR：
 *   ① Arduino 的预编译 IDF 未开启 CONFIG_ESP_TIMER_SUPPORTS_ISR_DISPATCH_METHOD，
 *      ESP_TIMER_ISR 不可用（要重编 IDF 才能打开）；
 *   ② twai_node_transmit() 带 timeout 参数、会阻塞等待队列，**不能**在 ISR 里调用
 *      （esp_twai 只提供 twai_node_receive_from_isr，没有对应的 transmit_from_isr）。
 *   因此定时器回调运行在 esp_timer 任务上下文——周期仍由硬件定时器保证，
 *   只是回调执行在任务里，无法被主循环的串口阻塞拖累。
 *
 * 设计约束：
 *   - 回调必须极短：只组帧 + 调 transmit，**不做任何日志/SERIAL 输出**；
 *   - 统计用独立计数器，主循环合并，避免与主循环的 s_stats 竞争；
 *   - 周期变化（can_lab_set_period）需要重启定时器。
 * ========================================================================== */

static esp_timer_handle_t s_tx_timer       = NULL;
static uint32_t           s_tx_timer_period_us = 0;
static volatile uint32_t  s_timer_tx_count = 0;   /* 由回调累加，主循环合并 */
static volatile uint32_t  s_timer_tx_fail  = 0;
static volatile uint32_t  s_timer_tx_seq   = 0;   /* 回调内自增的序号 */
static volatile uint32_t  s_timer_gap_max_us = 0; /* 相邻两次回调的最大间隔 */
static volatile uint32_t  s_timer_gap_last_us = 0;
static volatile uint32_t  s_timer_cb_us_max = 0;  /* 回调自身最长耗时 */

/* 回调里要用的发送 ID */
static uint32_t s_timer_tx_id = CAN_LAB_DEFAULT_TX_ID;

/** @brief 定时器回调：组一帧并发送。必须极短，禁止任何串口输出。 */
static void IRAM_ATTR tx_timer_cb(void *arg)
{
  (void)arg;

  if (!s_node) { return; }

  const int64_t now = esp_timer_get_time();
  const uint32_t gap = (uint32_t)(now - s_timer_gap_last_us);
  s_timer_gap_last_us = (uint32_t)now;
  if (gap > s_timer_gap_max_us) { s_timer_gap_max_us = gap; }

  const uint32_t seq = s_timer_tx_seq + 1U;
  s_timer_tx_seq = seq;

  uint8_t data[CAN_LAB_MAX_DLC];
  data[0] = (uint8_t)(seq & 0xFFU);
  data[1] = (uint8_t)((seq >> 8) & 0xFFU);
  data[2] = 0xE4U;
  data[3] = 0x05U;
  data[4] = 0xA5U;
  data[5] = 0x5AU;
  data[6] = 0xC3U;
  data[7] = 0x3CU;

  twai_frame_t tx = {};
  tx.header.id   = s_timer_tx_id;
  tx.header.dlc  = CAN_LAB_MAX_DLC;
  tx.header.ide  = 0;
  tx.header.rtr  = 0;
  tx.buffer      = data;
  tx.buffer_len  = CAN_LAB_MAX_DLC;

  const uint32_t t0 = (uint32_t)esp_timer_get_time();
  const esp_err_t err = twai_node_transmit(s_node, &tx, 0);  /* 0 = 不阻塞 */
  const uint32_t dt = (uint32_t)esp_timer_get_time() - t0;
  if (dt > s_timer_cb_us_max) { s_timer_cb_us_max = dt; }

  /* 显式读-改-写，避免 volatile ++ 的 deprecated 警告被 -Werror 拦下 */
  if (err == ESP_OK) { s_timer_tx_count = s_timer_tx_count + 1U; }
  else               { s_timer_tx_fail  = s_timer_tx_fail  + 1U; }
}

int can_lab_tx_timer_start_us(uint32_t id, uint32_t period_us)
{
  can_lab_tx_timer_stop();

  if (period_us < 100U) { return -1; }   /* 下限 100µs：再快就超过 500kbps 物理能力 */
  s_timer_tx_id = id;
  s_timer_tx_seq = 0;
  s_timer_tx_count = 0;
  s_timer_tx_fail = 0;
  s_timer_gap_max_us = 0;
  s_timer_gap_last_us = (uint32_t)esp_timer_get_time();
  s_timer_cb_us_max = 0;

  const esp_timer_create_args_t args = {
    .callback = tx_timer_cb,
    .arg      = NULL,
    .dispatch_method = ESP_TIMER_TASK,   /* 见上方说明：ISR 派发不可用 */
    .name     = "can_tx",
    .skip_unhandled_events = true,       /* 卡顿时跳过错过的节拍，不补发 */
  };

  esp_err_t err = esp_timer_create(&args, &s_tx_timer);
  if (err != ESP_OK) { s_tx_timer = NULL; return -2; }

  s_tx_timer_period_us = period_us;
  err = esp_timer_start_periodic(s_tx_timer, s_tx_timer_period_us);
  if (err != ESP_OK) {
    esp_timer_delete(s_tx_timer);
    s_tx_timer = NULL;
    return -3;
  }
  return 0;
}

int can_lab_tx_timer_start(uint32_t id, uint32_t period_ms)
{
  if (period_ms == 0U) { return -1; }
  return can_lab_tx_timer_start_us(id, period_ms * 1000U);
}

void can_lab_tx_timer_stop(void)
{
  if (s_tx_timer) {
    esp_timer_stop(s_tx_timer);
    esp_timer_delete(s_tx_timer);
    s_tx_timer = NULL;
  }
}

bool can_lab_tx_timer_running(void) { return s_tx_timer != NULL; }

void can_lab_tx_timer_stats(uint32_t *count, uint32_t *fail, uint32_t *seq,
                            uint32_t *gap_max_us, uint32_t *gap_last_us,
                            uint32_t *cb_us_max)
{
  if (count)      { *count      = s_timer_tx_count; }
  if (fail)       { *fail       = s_timer_tx_fail; }
  if (seq)        { *seq        = s_timer_tx_seq; }
  if (gap_max_us) { *gap_max_us = s_timer_gap_max_us; }
  if (gap_last_us){ *gap_last_us= s_timer_gap_last_us; }
  if (cb_us_max)  { *cb_us_max  = s_timer_cb_us_max; }
}