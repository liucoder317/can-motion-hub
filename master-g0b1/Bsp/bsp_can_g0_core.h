#ifndef BSP_CAN_G0_CORE_H
#define BSP_CAN_G0_CORE_H

#include <stdbool.h>
#include <stdint.h>

#define CAN_CORE_SLOTS 3U
#define CAN_CORE_BACKOFF_MS 201U
#define CAN_CORE_RETRY_US 50U
#define CAN_CORE_ABORT_WINDOW_US 300U

typedef enum { CAN_SLOT_EMPTY, CAN_SLOT_NORMAL, CAN_SLOT_MGMT, CAN_SLOT_ESTOP } CanSlotKind_t;
typedef enum { CAN_BO_NONE, CAN_BO_ENTER, CAN_BO_BACKOFF, CAN_BO_RECOVERING, CAN_LINK_RECOVERED } CanBoState_t;
typedef enum { CAN_RECOVER_WAIT, CAN_RECOVER_CLEAR_INIT, CAN_RECOVER_RESET } CanRecovery_t;

typedef struct
{
    CanSlotKind_t kind;
    uint16_t can_id;
    uint32_t tx_gen, token;
    bool abort_requested, retired; /* 所属轴已停发，等待硬件确认撤销 */
} CanSlot_t;

typedef struct
{
    uint32_t fqs; /* 原始队列状态，仅使用满标志和写指针 */
    uint8_t brp, bar, bto, bcf; /* 在途、待接纳、发送成功、取消完成 */
} CanTxSnapshot_t;

typedef struct
{
    uint16_t id;
    uint8_t dlc;
    const uint8_t *data; /* 至少 8 字节，调用期间有效 */
    uint32_t gen, token;
} CanRequest_t;

typedef struct
{
    void *ctx;
    CanTxSnapshot_t (*sample_tx)(void *ctx);
    uint8_t (*submit)(void *ctx, const CanRequest_t *tx); /* 成功返回实际单槽位掩码，失败返回零 */
    bool (*abort)(void *ctx, uint8_t mask);
} CanPort_t;

typedef uint32_t (*CanReadStatus_t)(void *ctx, uint32_t *ecr);

typedef struct
{
    CanSlot_t tx_slots[CAN_CORE_SLOTS];
    uint8_t occupied;
    bool submitting, cancel_ordinary, safety_latch, estop_tx_pending;
    uint8_t estop_src;
    uint32_t fault_gen;
    struct { uint32_t gen, token; bool sent; } done; /* 单个有序管理事务，按 token 消费 */
    uint32_t tx_normal_throttled_cnt, estop_requested_cnt, estop_enqueued_cnt;
    uint32_t estop_tx_completed_cnt, estop_abort_timeout_cnt, bus_off_cnt;
    CanBoState_t bo;
    uint32_t bo_since_ms;
    bool recovery_started, reset_required;
    uint8_t tec, rec, last_lec;
} CanCore_t;

/* 调用方串行化全部访问。一次调用只做一次尝试，等待和重配在临界区外完成。 */
void CanCore_Init(CanCore_t *c);
unsigned CanCore_Free(const CanCore_t *c);
bool CanCore_Offline(const CanCore_t *c);
bool CanCore_Quiet(const CanCore_t *c);
void CanCore_Trip(CanCore_t *c, uint8_t source);
void CanCore_CancelOrdinary(CanCore_t *c);
bool CanCore_TrySend(CanCore_t *c, const CanPort_t *port, const CanRequest_t *tx);
void CanCore_Service(CanCore_t *c, const CanPort_t *port);
void CanCore_AbortTimeout(CanCore_t *c);
/* 仅在主站确认本代显式复位成功时调用。 */
bool CanCore_Release(CanCore_t *c, uint32_t gen);
void CanCore_SampleErrorCounters(CanCore_t *c, CanReadStatus_t read_status, void *ctx, uint32_t now_ms);
CanRecovery_t CanCore_PollRecovery(CanCore_t *c, uint32_t now_ms);
/* 确认外设清理与启动成功后调用，仍需下一次状态采样确认恢复。 */
void CanCore_RecoveryStarted(CanCore_t *c);

#endif
