#ifndef HUB_MASTER_H
#define HUB_MASTER_H

#include <stdbool.h>
#include <stdint.h>
#include "motion_can_proto.h"

/* 所有毫秒时间戳来自同一递增的 32 位时基。接收时保留发送门禁的故障代次。 */
typedef struct
{
    uint16_t id;
    uint8_t dlc, data[8];
    uint32_t rx_tick_ms, gen;
} HubRx_t;

typedef struct
{
    uint16_t id;
    uint8_t dlc, data[8];
    uint32_t gen, token;
} HubTx_t;

typedef struct
{
    MotionCan_FaultCode_t code;
    uint8_t node;
    uint16_t aux;
    uint32_t ms;
} HubFault_t;

typedef struct
{
    HubFault_t fatal, warn;
    uint32_t warn_count, echo_count;
} HubEvents_t;

/* 独立事件槽。生产、快照取走及读取当前锁存状态由调用方短临界区串行化。 */
bool HubEvents_Emcy(HubEvents_t *events, const HubRx_t *rx, bool dual, bool latched);
HubFault_t HubEvents_TakeFatal(HubEvents_t *events);

#define HUB_MAX_TX_PER_STEP 2U
#define HUB_STROKE_001MM 24000U
#define HUB_UNLOCK_MS 50U

typedef enum { HUB_CMD_NONE, HUB_CMD_ENABLE, HUB_CMD_TARGET, HUB_CMD_CLEAR, HUB_CMD_RESET,
               HUB_CMD_HOME, HUB_CMD_MOVE, HUB_CMD_DISABLE } HubCommandKind_t;
typedef struct
{
    HubCommandKind_t kind;
    uint8_t node;
    uint32_t epoch; /* 串口收到完整行时的代次，故障及事务跨越后失效 */
    int32_t pos_mrad;
    uint16_t max_vel_crad_s;
    uint16_t pos_001mm, freq_hz;
} HubCommand_t;

typedef struct
{
    uint32_t token, gen, ms;
    bool sent; /* 成功完成为真。提交被拒或取消也需回传对应非零 token。 */
} HubCompletion_t;

typedef struct
{
    uint32_t now_ms, fault_gen;
    bool safety_latch, bus_off, tx_quiet;
    HubFault_t fault; /* 安全任务已处理的首故障，无需再次广播 */
    HubCompletion_t done;
    const HubRx_t *rx; /* 按接收顺序，最多 MASTER_FEEDBACK_DEPTH 帧 */
    uint8_t rx_count;
    HubCommand_t cmd;
} HubInput_t;

typedef enum { HUB_OK, HUB_REJECTED, HUB_TIMEOUT, HUB_RESET_REFUSED, HUB_TX_FAILED } HubResult_t;
typedef struct
{
    HubTx_t tx[HUB_MAX_TX_PER_STEP]; /* 急停交给安全入口。其他帧仅限本拍，禁止积压重放。 */
    uint8_t count;
    bool cancel_ordinary, release_latch; /* 先撤销旧请求再投递。释放必须原子复核 fault_gen。 */
    HubResult_t result;
} HubOutput_t;

typedef enum
{
    HUB_IDLE, HUB_MODE_TX, HUB_SEED, HUB_ENABLE_TX, HUB_WAIT_OP, HUB_RUN,
    HUB_DISABLE_TX, HUB_WAIT_IDLE, HUB_CLEAR_TX, HUB_RESET_TX, HUB_WAIT_RESET,
    HUB_HOME_TX, HUB_WAIT_HOME, HUB_AXIS_OFF_TX, HUB_WAIT_OFF, HUB_UNLOCK_QUIET
} HubPhase_t;

typedef struct
{
    bool online, active, homing, homed, stopping, awaiting_stop;
    uint16_t pos_001mm;
    uint8_t last_seq;
    uint32_t last_rx_ms, last_seq_advance_ms, seq_gap_cnt;
    MotionCan_State_t state;
    MotionCan_FaultCode_t fault;
    int16_t pos_mrad;
} HubAxis_t;

typedef struct
{
    HubAxis_t axis[2];
    HubCommand_t pending;
    uint32_t queued_ms, disable_since_ms;
    uint8_t manage_node, idle_mask;
    bool moving;
    uint16_t target_001mm, freq_hz;
    bool dual, warning_latched, estop_level_cleared;
    MotionCan_State_t state;
    HubPhase_t phase;
    MotionCan_FaultCode_t first_fault;
    uint8_t first_node, reset_node, reset_mask;
    uint32_t fault_gen, cmd_epoch, token, start_ms, sent_ms;
    uint8_t phase_tick, pos_seq, hold_seq, hb_seq;
    int32_t target_pos_mrad;
    uint16_t max_vel_crad_s;
} HubMaster_t;

void HubMaster_Init(HubMaster_t *hub, bool dual);
/* 初始化后只有周期控制任务写 hub。每次最多产生一拍输出。 */
void HubMaster_ReleaseConfirmed(HubMaster_t *hub, uint32_t gen);
void HubMaster_Step5ms(HubMaster_t *hub, const HubInput_t *in, HubOutput_t *out);

#endif
