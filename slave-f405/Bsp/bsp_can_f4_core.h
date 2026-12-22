#ifndef BSP_CAN_F4_CORE_H
#define BSP_CAN_F4_CORE_H

#include <stdbool.h>
#include <stdint.h>

/* bxCAN 硬件参数与固定 CAN ID */
#define CAN_F4_TX_MAILBOXES         (3U)
#define CAN_F4_TME_ALL_EMPTY        (0x07U)
#define CAN_F4_BO_BACKOFF_MS        (201U)
#define CAN_F4_RX_DRAIN_MAX         (8U)
#define CAN_F4_EMCY_SLOTS           (16U)

#define CAN_F4_ID_EMCY_STEPPER      (0x082U)
#define CAN_F4_ID_TPDO1_STEPPER     (0x182U)

/* Bus-Off 恢复状态 */
typedef enum
{
    CAN_F4_BO_NONE = 0U,
    CAN_F4_BO_ENTER = 1U,
    CAN_F4_BO_BACKOFF = 2U,
    CAN_F4_BO_RECOVERED = 3U
} CanF4BoState_t;

/* Bus-Off 轮询返回结果 */
typedef enum
{
    CAN_F4_POLL_ONLINE = 0U,
    CAN_F4_POLL_ENTERED_BO = 1U,
    CAN_F4_POLL_BACKOFF_WAIT = 2U,
    CAN_F4_POLL_STEP_FAILED = 3U,
    CAN_F4_POLL_REENTERED_BO = 4U,
    CAN_F4_POLL_RECOVERED = 5U
} CanF4PollResult_t;

/* CAN_TSR 发送状态寄存器抽样快照 */
typedef struct
{
    uint8_t rqcp_mask; /* bit0..2: RQCP0/1/2 发送请求完成标志 */
    uint8_t txok_mask; /* bit0..2: TXOK0/1/2 发送成功确认标志 */
    uint8_t tme_mask;  /* bit0..2: TME0/1/2 邮箱空闲标志 */
} CanF4TxSnapshot_t;

/* Bus-Off 轮询时读取的外设即时状态 */
typedef struct
{
    bool boff_active;  /* CAN_ESR.BOFF 当前是否置位 */
    uint8_t tme_mask;  /* CAN_TSR.TME[2:0] 空闲掩码 */
    bool is_listening; /* HAL_CAN 状态是否处于可重启的 LISTENING 态 */
} CanF4HwStatus_t;

/* 待发 EMCY 载荷条目（对应 0x082，4 字节） */
typedef struct
{
    uint8_t fault_code;
    uint8_t severity;
    uint16_t aux_value;
} CanF4EmcyEntry_t;

/* 待发标准帧请求 */
typedef struct
{
    uint16_t id;
    uint8_t dlc;
    uint8_t data[8];
} CanF4TxFrame_t;

/* bxCAN 硬件抽象回调接口（纯 C 核心零 HAL 依赖） */
typedef struct
{
    void *ctx;
    CanF4TxSnapshot_t (*sample_tx)(void *ctx);
    void (*clear_rqcp)(void *ctx, uint8_t rqcp_mask);
    /* 成功入箱返回邮箱号 0..2，失败返回 -1 */
    int8_t (*submit_tx)(void *ctx, const CanF4TxFrame_t *frame);
    void (*abort_all_tx)(void *ctx);
    /* 有界排空硬件 RX FIFO 所需接口 */
    uint8_t (*hw_rx_pending)(void *ctx);
    bool (*hw_rx_pop_discard)(void *ctx);
    /* Bus-Off 双路径外设控制接口 */
    bool (*stop)(void *ctx);
    bool (*deinit)(void *ctx);
    bool (*rcc_force_reset)(void *ctx);
    bool (*init)(void *ctx);
    bool (*config_filter)(void *ctx);
    bool (*start)(void *ctx);
    bool (*activate_notify)(void *ctx);
    bool (*is_bus_off)(void *ctx);
    void (*flush_soft_rx)(void *ctx);
} CanF4Port_t;

/* F405 bxCAN 核心状态结构 */
typedef struct
{
    uint16_t pending_emcy_mask;
    CanF4EmcyEntry_t emcy_slots[CAN_F4_EMCY_SLOTS];

    bool emcy_in_flight;
    uint8_t emcy_mailbox;
    uint8_t emcy_inflight_slot;

    bool tpdo_in_flight;
    uint8_t tpdo_mailbox;

    CanF4BoState_t bo_state;
    uint32_t bo_since_ms;
    bool reset_required;
    uint32_t rx_order_gate;

    uint32_t emcy_tx_ok_cnt;
    uint32_t emcy_tx_fail_cnt;
    uint32_t tpdo_tx_ok_cnt;
    uint32_t tpdo_tx_fail_cnt;
    uint32_t tpdo_throttled_cnt;
    uint32_t bus_off_cnt;
    uint32_t bo_restart_ok_cnt;
    uint32_t bo_reset_ok_cnt;
    uint32_t bo_step_fail_cnt;
} CanF4Core_t;

void CanF4Core_Init(CanF4Core_t *c);

/* 将故障编码映射到固定 EMCY 槽位 0..15 */
uint8_t CanF4Core_EmcySlotFromFault(uint8_t fault_code);

/* 登记一帧待确认 EMCY（仅 TXOK==1 可清除，FAULT_RESET 严禁清除） */
bool CanF4Core_QueueEmcy(CanF4Core_t *c, uint8_t fault_code,
                         uint8_t severity, uint16_t aux_value);

bool CanF4Core_HasPendingEmcy(const CanF4Core_t *c);
bool CanF4Core_IsOffline(const CanF4Core_t *c);
bool CanF4Core_IsBusOffRecovered(const CanF4Core_t *c);

/* 主循环在 FAULT_RESET 核销 CAN_BUS_OFF 后调用，将 BO_RECOVERED 归位至 BO_NONE */
bool CanF4Core_AckRecovered(CanF4Core_t *c);

/* 采样 CAN_TSR 后按 RQCP/TXOK 结算在途邮箱（仅 TXOK==1 清 pending_emcy） */
void CanF4Core_ProcessTxConfirm(CanF4Core_t *c, const CanF4TxSnapshot_t *snap);

/* 有界排空硬件 RX FIFO（最多读 CAN_F4_RX_DRAIN_MAX 次，读失败或仍非空返回 false） */
bool CanF4Core_DrainHwRxFifos(const CanF4Port_t *port);

/* 服务发送队列：采样确认、写 1 清 RQCP，按邮箱预留规则提交 0x082 与可选 0x182 */
void CanF4Core_ServiceTx(CanF4Core_t *c, const CanF4Port_t *port,
                         const uint8_t *tpdo_data8, bool send_tpdo);

/* 外部 ISR 或状态采样发现 Bus-Off 时调用 */
void CanF4Core_OnBusOff(CanF4Core_t *c, uint32_t now_ms);

/* 推进 Bus-Off 退避、RESTART/RESET 双路径恢复与有界 FIFO 排空 */
CanF4PollResult_t CanF4Core_PollBusOff(CanF4Core_t *c, const CanF4Port_t *port,
                                       const CanF4HwStatus_t *hw_status,
                                       uint32_t now_ms);

#endif
