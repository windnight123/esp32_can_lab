/**
  ******************************************************************************
  * @file    can_lab.h
  * @brief   ESP32-S3 TWAI 驱动层接口（CAN 回环试验台）。
  ******************************************************************************
  * 这一层只做「把 CAN 收发变成可用的接口」，不含演示逻辑与命令解析。
  *
  * 与 STM32 bxCAN 的本质差别（实测得出，不是抄文档）：
  *
  *   旧 driver/twai 只有 NORMAL / NO_ACK / LISTEN_ONLY，**没有回环**，而且
  *   NO_ACK 下控制器不会接收自己发出的帧 —— 实测 tec=0 但 ts=0 收不到。
  *   新 esp_twai 组件（IDF 5.5 / core 3.3.x）多了两个独立开关：
  *
  *       flags.enable_self_test  :: 发送不要求 ACK
  *       flags.enable_loopback   :: 控制器把自己发出的帧接收回来
  *
  *   **两者必须同时为 1**，才能在没有任何外部器件的条件下完成收发闭环。
  *   单独开 loopback 会在无 ACK 时反复报总线错误（实测 error 回调 794 次）；
  *   单独开 self_test 能发成功但收不到（实测 rx 收不到）。
  *   实测证据见工程 过程记录.md。
  *
  * 并发模型：接收由 esp_twai 的 rx_done 中断回调把帧搬进软件环形队列，
  * 主循环用 can_lab_rx_pop() 取。单生产者（中断）/单消费者（主循环），
  * 写索引 volatile，头尾各由一方修改，故不需要临界区。
  ******************************************************************************
  */

#ifndef __CAN_LAB_H
#define __CAN_LAB_H

#include <stdint.h>
#include <stdbool.h>
#include "driver/gpio.h"

/* ---- 硬件引脚（YD-ESP32-S3-N16R8 排针上可用脚；GPIO35/36/37 被 PSRAM 占用，不可用） ---- */
#define CAN_LAB_TX_GPIO       4
#define CAN_LAB_RX_GPIO       5

/* ---- 常量 ---- */
#define CAN_LAB_RX_QUEUE_LEN  32U     /* 软件接收队列深度 */
#define CAN_LAB_MAX_DLC       8U      /* CAN 2.0 单帧最大数据字节 */

/* ---- 节点 ID 约定 ----
 * 两个节点必须用不同 ID。历史版本两端都是 0x123、数据布局也相同，导致真实总线
 * 上本机无法区分"自己发的帧"和"对端发的帧"：接收侧会把对端帧误判成自己的回环
 * 回声，match 变成假阳性。现在 ESP32 发 0x102、F103 发 0x101，判定互不干扰。 */
#define CAN_LAB_DEFAULT_TX_ID    0x102U   /* 本机（ESP32）发送 ID */
#define CAN_LAB_PEER_ID          0x101U   /* 对端（F103）发送 ID */

/* ---- 波特率允许范围（位/秒） ---- */
#define CAN_LAB_RATE_MIN      125000U
#define CAN_LAB_RATE_MAX      1000000U

/* ---- 故障监督参数（与 f103 工程同思路：反复掉线要锁存，宁可停不刷屏） ---- */
#define CAN_LAB_RECOVER_COOLDOWN_MS   100U
#define CAN_LAB_FLAP_WINDOW_MS        5000U
#define CAN_LAB_FLAP_LIMIT            5U

/* ---- 通信超时监视（与 f103 工程同名同义，便于两端对数） --------------------
 * 阀值 2000ms：10ms 周期下 = 20 帧，足以滤掉偶发抖动，又能及时反映失联。
 * 语义：连续多久没收到**任何**帧（对端心跳或其它帧都算）。
 *
 * 刻意只计数、只上报，**不自动处置**：
 *   对端不发帧 ≠ 总线故障。此时自动重启总线会打断本来正常的通信，
 *   并与既有 bus-off 恢复链竞态。处置策略应由上层决定。
 * ------------------------------------------------------------------------- */
#define CAN_LAB_TIMEOUT_MS            2000U
#define CAN_LAB_TIMEOUT_REPORT_MS     10000U

/* ---- 类型 ---- */

/** 工作模式。loop 是零器件回环；bus 是真实总线（需要收发器或对端）。 */
typedef enum {
  CAN_LAB_MODE_LOOP = 0,   /**< 纯软件回环：self_test + loopback，不需要任何外部器件 */
  CAN_LAB_MODE_BUS  = 1    /**< 真实总线：正常模式，需要外部收发器与对端节点 */
} can_lab_mode_t;

/** 控制器状态（对外统一命名，屏蔽 driver 内部枚举差异）。 */
typedef enum {
  CAN_LAB_ST_STOPPED = 0,
  CAN_LAB_ST_RUN,
  CAN_LAB_ST_BUSOFF,
  CAN_LAB_ST_RECOVERING,
  CAN_LAB_ST_LATCHED
} can_lab_state_t;

/** 监督器状态。 */
typedef enum {
  CAN_LAB_SUP_RUN = 0,
  CAN_LAB_SUP_RECOVERING,
  CAN_LAB_SUP_LATCHED
} can_lab_sup_state_t;

/** 一帧（收或发的通用形态）。 */
typedef struct {
  uint32_t id;
  uint8_t  dlc;
  uint8_t  data[CAN_LAB_MAX_DLC];
  uint8_t  ext;        /**< 1 = 29 位扩展帧 */
  uint32_t tick_ms;    /**< 接收时刻（毫秒） */
  uint32_t rx_us;      /**< 接收时刻（微秒，中断里打的点）。
                            回环延迟必须用这个算，不能用主循环排空队列的时刻——
                            [stat] 打印本身会阻塞约 11ms，用后者会算出假的 11ms 延迟。 */
} can_lab_frame_t;

/** 收发统计。大部分字段由主循环写，中断侧只写 rx_frames/rx_dropped。 */
typedef struct {
  uint32_t tx_requested;   /**< 请求发送次数 */
  uint32_t tx_ok;          /**< transmit 返回成功次数 */
  uint32_t tx_fail;        /**< 发送失败次数（队列满/无 ACK 等） */
  uint32_t rx_frames;      /**< 中断搬入软件队列的帧数 */
  uint32_t rx_dropped;     /**< 软件队列满导致丢弃 */
  uint32_t rx_mismatch;    /**< 收回的帧与发出的内容不符，且也不属于对端 */
  uint32_t match;          /**< 收回且内容完全一致的帧数（回环自测才增长） */
  uint32_t rx_peer;        /**< 收到对端（F103，ID=PEER_STD_ID）的帧数。真实总线上靠它判定链路通 */

  uint32_t tec;            /**< 最近一次读到的发送错误计数器 */
  uint32_t rec;            /**< 最近一次读到的接收错误计数器 */
  uint32_t bus_err;        /**< 总线错误累计（来自 driver record） */
  uint32_t busoff_events;  /**< 进入 bus-off 次数（边沿） */
  uint32_t recoveries;     /**< 软件恢复成功次数 */
  uint32_t fault_latched;  /**< 1 = 已锁存 */

  /* ---- 通信超时监视（只计数不处置，语义同 f103 工程）---- */
  uint32_t timeout_events;    /**< 连续 >= CAN_LAB_TIMEOUT_MS 未收到帧的次数（边沿计数） */
  uint32_t timeout_ms_last;   /**< 最近一次超时的持续时长(ms) */
  uint32_t timeout_ms_max;    /**< 历史最长超时(ms) */
  uint32_t timeout_active_ms; /**< 当前超时已持续(ms)；未超时为 0 */

  /* ---- 发送路径诊断（"幽灵成功"探测）---- */
  uint32_t tx_us_max;      /**< 单次 twai_node_transmit 最大耗时(µs) */
  uint32_t tx_us_zero;     /**< 耗时 0µs 就返回的调用次数（可疑） */
  int32_t  tx_err_last;    /**< 最近一次发送错误码 */

  uint32_t burst_sent;     /**< 最近一轮压力的发送数 */
  uint32_t burst_ok;       /**< 最近一轮压力的成功数 */
  uint32_t burst_ms;       /**< 最近一轮压力耗时 */
} can_lab_stats_t;

/** 运行配置（可被命令层修改）。 */
typedef struct {
  can_lab_mode_t mode;
  uint32_t rate;        /**< bit/s */
  uint32_t tx_id;       /**< 11 位标准 ID */
  uint32_t period_ms;   /**< 周期发送间隔 */
  uint32_t filter_id;
  uint32_t filter_mask;
  uint8_t  tx_enabled;  /**< 周期发送开关 */
  uint8_t  accept_ext;  /**< 1 = 过滤器改用扩展帧 ID 过滤（排障用）。
                            硬件只有一个掩码过滤器，默认 0（沿用标准帧配置）。
                            注意：mask=0（默认）时是全通，is_ext 不参与筛选，
                            扩展帧本来就能收到；此开关只在 mask 非零时有区分意义。 */
} can_lab_cfg_t;

/* ---- 生命周期 ---- */

/**
  * @brief 以指定模式启动 TWAI。
  * @note  内部会先 uninstall 旧节点再建新的，所以可在运行中反复调用换模式。
  * @retval 0 成功；负值为失败码（-1 建节点失败 / -2 配过滤器 / -3 注册回调 / -4 enable）
  */
int can_lab_start(const can_lab_cfg_t *cfg);

/** @brief 停止并释放节点。 */
void can_lab_stop(void);

/** @brief 当前是否已启动。 */
bool can_lab_is_started(void);

/* ---- 收发 ---- */

/**
  * @brief 发送一帧标准数据帧。
  * @retval 0 成功；负值失败
  */
int can_lab_send(uint32_t std_id, const uint8_t *data, uint8_t dlc);

/**
 * @brief 发送一帧（可指定标准/扩展帧）。
 *
 * 与 can_lab_send() 的区别仅在于能发 29 位扩展帧。排障时必须能主动制造扩展帧，
 * 才能验证接收侧到底能不能收到 —— 否则"没收到"永远无法区分是"总线上没有"
 * 还是"本机根本不接受"。
 *
 * @param ext 0 = 标准帧（id 上限 0x7FF），1 = 扩展帧（id 上限 0x1FFFFFFF）
 * @return 0 成功；-1 未启动；-2 dlc 越界；-3 发送失败；-4 id 越界
 */
int can_lab_send_ex(uint32_t id, uint8_t ext, const uint8_t *data, uint8_t dlc);

/**
  * @brief 从软件接收队列取一帧。
  * @retval 1 取到；0 空
  */
uint8_t can_lab_rx_pop(can_lab_frame_t *frame);

/* ---- 配置与状态 ---- */

/** @brief 修改波特率（会重建节点，返回 0 成功）。 */
int can_lab_set_rate(uint32_t rate);

/** @brief 修改过滤器（会重建节点，返回 0 成功）。 */
int can_lab_set_filter(uint32_t id, uint32_t mask);

/** @brief 修改模式（会重建节点，返回 0 成功）。 */
int can_lab_set_mode(can_lab_mode_t mode);

/** @brief 读取当前配置副本。 */
void can_lab_get_cfg(can_lab_cfg_t *out);

/** @brief 读取统计副本。 */
void can_lab_stats(can_lab_stats_t *out);

/** @brief 清零统计（不动故障锁存）。 */
void can_lab_clear_stats(void);

/** @brief 读一次 driver 状态刷新 tec/rec/state。 */
void can_lab_refresh_status(void);

/** @brief 记录一次回环校验结果（ok=1 计入 match，否则计入 mismatch）。 */
void can_lab_note_match(bool ok);

/** @brief 记录收到一帧**对端节点**（F103）的帧。
  * @note  与 match/mismatch 互斥：在真实总线模式下本机收不到自己的帧，
  *        match 恒为 0 是正常的，链路健康与否要看 rx_peer。 */
void can_lab_note_peer(void);

/** @brief 当前软件接收队列里的待取帧数。 */
uint32_t can_lab_queue_depth(void);

/** @brief 队列容量。 */
uint32_t can_lab_queue_capacity(void);

/**
  * @brief 丢弃软件接收队列里所有待取帧（不计入 match/mismatch）。
  * @note  压力测试后用它清理突发帧，避免污染常规的收发一致性统计。
  */
void can_lab_drop_rx_queue(void);

/** @brief 统一状态。 */
can_lab_state_t can_lab_state(void);

/** @brief 监督器状态。 */
can_lab_sup_state_t can_lab_sup_state(void);

/* ---- 错误恢复 ---- */

/**
  * @brief 错误监督器，主循环每轮调用。
  * @note  仅 BUS 模式会遇到 bus-off；LOOP 模式有自应答，正常不会 bus-off。
  */
void can_lab_service(uint32_t now_ms);

/** @brief 手动清除锁存故障。 */
void can_lab_clear_fault(void);

/* ---- 通信超时监视 ---------------------------------------------------------
  * 语义与设计约束见本文件顶部 CAN_LAB_TIMEOUT_MS 处。
  * 要点：**只计数、只上报，不自动处置总线**。
  * ------------------------------------------------------------------------- */

/** 取走"该打一条超时日志"的标志（读后自动清零）。
  * 驱动层不直接打印（不依赖串口），由 .ino 负责输出。 */
uint8_t can_lab_timeout_take_log_flag(void);

/* ---- 压力测试 ---- */

/* ---- esp_timer 周期发送（方案 A）----
 *
 * 与主循环 millis 轮询的周期发送并存，由应用层二选一。
 * 为什么需要它：主循环会被串口日志阻塞（实测最坏 gap 30ms），
 * 导致"周期设 2ms"实际只跑到约 124 帧/秒。改用 esp_timer 后，
 * 触发由硬件周期定时器保证，不再受主循环轮次影响。
 *
 * 注意回调运行在 esp_timer 任务上下文（不是 ISR）：
 * Arduino 预编译 IDF 未开启 ESP_TIMER_ISR 派发，
 * 且 twai_node_transmit 带 timeout 参数、不能用于 ISR。 */

/**
  * @brief 启动 esp_timer 周期发送。
  * @param id        发送用标准 ID
  * @param period_ms 周期（毫秒，>=1）
  * @retval 0 成功；-1 周期非法；-2 创建定时器失败；-3 启动失败
  */
int  can_lab_tx_timer_start(uint32_t id, uint32_t period_ms);

/**
  * @brief 微秒版：用于测 1000 帧/秒以上（period_ms 精度不够）。
  * @param period_us 周期微秒，下限 100µs
  * @retval 0 成功；-1 周期非法；-2 创建失败；-3 启动失败
  */
int  can_lab_tx_timer_start_us(uint32_t id, uint32_t period_us);

/** @brief 停止并删除周期发送定时器。 */
void can_lab_tx_timer_stop(void);

/** @brief 定时器当前是否在运行。 */
bool can_lab_tx_timer_running(void);

/**
  * @brief 读取定时器发送统计。
  * @param count/fail/seq  发送成功数/失败数/序号
  * @param gap_max_us      相邻两次回调的最大间隔（µs）——判断定时精度
  * @param gap_last_us     上一次间隔
  * @param cb_us_max       回调自身最长耗时（µs）——判断回调是否足够短
  */
void can_lab_tx_timer_stats(uint32_t *count, uint32_t *fail, uint32_t *seq,
                            uint32_t *gap_max_us, uint32_t *gap_last_us,
                            uint32_t *cb_us_max);

/**
  * @brief 连续发送 n 帧（同一 ID、递增内容），统计成功数与耗时。
  * @param n      帧数（上限 2000）
  * @param tx_id  发送用的标准 ID。**显式传入而不是取驱动层副本** ——
  *               驱动层只保存"上次建节点时的配置"，应用层改了 ID 后它不会同步，
  *               内部取副本会导致压力测试发到错误的 ID 上（实测发现的双事实源）。
  * @param out    输出统计（可为 NULL）
  * @note  阻塞式。
  */
void can_lab_burst(uint32_t n, uint32_t tx_id, can_lab_stats_t *out);

#endif /* __CAN_LAB_H */