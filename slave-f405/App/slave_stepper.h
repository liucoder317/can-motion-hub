#ifndef SLAVE_STEPPER_H
#define SLAVE_STEPPER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bsp_can_f4_core.h"
#include "bsp_safety_f4_core.h"
#include "motion_can_proto.h"
#include "stepper_cfg.h"
#include "stepper_motion.h"

/* 诊断展开停稳采集常量（63 预触发 + 449 后触发 = 512 样，严格截止 448.0 ms） */
#define STEPPER_DIAG_PRE_SAMPLES        (63U)
#define STEPPER_DIAG_POST_SAMPLES       (449U)
#define STEPPER_DIAG_TOTAL_SAMPLES      (512U)
#define STEPPER_DIAG_T_OBS_US           (448000U)
#define STEPPER_HARD_LIMIT_RELEASE_MS   (20U)

/* 内部故障辅助编码 */
#define STEPPER_AUX_QSTOP_TIMEOUT       (0x0101U)
#define STEPPER_AUX_TIM5_FAULT          (0x0102U)
#define STEPPER_AUX_CAN_RF0L            (0x0103U)
#define STEPPER_AUX_STEP_COMP_SAT       (0x0104U)

/* 活动故障位图掩码（逐故障复位条件取逻辑或） */
#define SLAVE_FAULT_BIT_ESTOP           (1U << 0)
#define SLAVE_FAULT_BIT_BUS_OFF         (1U << 1)
#define SLAVE_FAULT_BIT_HARD_LIMIT      (1U << 2)
#define SLAVE_FAULT_BIT_STEP_LOSS_FATAL (1U << 3)
#define SLAVE_FAULT_BIT_HOMING_TIMEOUT  (1U << 4)
#define SLAVE_FAULT_BIT_QSTOP_TIMEOUT   (1U << 5)
#define SLAVE_FAULT_BIT_TIM5            (1U << 6)
#define SLAVE_FAULT_BIT_ENCODER         (1U << 7)
#define SLAVE_FAULT_BIT_CAN_WDG         (1U << 8)
#define SLAVE_FAULT_BIT_CAN_RF0L        (1U << 9)

/* 轨 1：常驻实时 1 kHz 展开编码器安全停稳滑窗（永不冻结） */
typedef struct
{
    int32_t ring[STEPPER_STANDSTILL_SAMPLES];
    uint8_t head;
    uint8_t valid_samples;
    uint16_t last_raw16;
    int32_t cur_unwrapped;
    uint32_t last_sample_ms;
    bool has_sample;
} StepperStandstillWin_t;

/* 轨 2：512 样触发冻结展开编码器诊断采集缓冲 */
typedef enum
{
    STEPPER_DIAG_ARMED = 0U,
    STEPPER_DIAG_CAPTURING = 1U,
    STEPPER_DIAG_FROZEN = 2U
} StepperDiagState_t;

typedef struct
{
    StepperDiagState_t state;
    int32_t pre_ring[STEPPER_DIAG_PRE_SAMPLES];
    uint8_t pre_head;
    uint8_t pre_count;
    int32_t samples[STEPPER_DIAG_TOTAL_SAMPLES];
    uint16_t post_count;
    uint16_t last_raw16;
    int32_t cur_unwrapped;
    uint32_t last_sample_ms;
    bool has_sample;
    uint32_t trig_us;
    uint32_t phi_us;
    bool phi_latched;
    uint32_t sample_drop_cnt;
    bool buf_overflow;
} StepperDiagFreezeBuf_t;

/* 单次机械停稳评估结果 */
typedef enum
{
    STEPPER_SETTLE_INVALID = 0U,
    STEPPER_SETTLE_OBSERVED = 1U,
    STEPPER_SETTLE_RIGHT_CENSORED = 2U
} StepperSettleStatus_t;

typedef struct
{
    StepperSettleStatus_t status;
    uint32_t t_settle_us;      /* 有效未删失时为 <= 448000 us 实测值 */
    uint32_t t_quiet_start_us; /* 有效未删失时为 t_settle_us - 20000 us */
    uint32_t late_window_us;   /* 若在 > 448.0 ms 才达标，仅作辅助诊断记录 */
} StepperSettleSample_t;

/* 精确排序秩右删失分位数结果 */
typedef enum
{
    STEPPER_QUANTILE_NO_VALID = 0U,
    STEPPER_QUANTILE_EXACT = 1U,
    STEPPER_QUANTILE_CENSORED_GT_TOBS = 2U
} StepperQuantileStatus_t;

typedef struct
{
    StepperQuantileStatus_t status;
    uint32_t n_valid;
    uint32_t n_obs;
    uint32_t n_cens;
    uint32_t n_invalid;
    uint32_t rank_q;
    uint32_t value_us;
} StepperQuantileResult_t;

/* 步进从站纯 C 核心状态机 */
typedef struct
{
    MotionCan_StateMachine_t sm;
    StepperStandstillWin_t standstill;

    bool pb2_en;
    bool homed;
    int32_t cmd_step;
    int32_t actual_step;
    int32_t target_step;
    uint16_t cur_freq_hz;
    uint16_t max_freq_hz;
    uint8_t cur_dir;

    /* 首次断电位置基准锁定与新鲜 21 样停稳复核解耦 */
    bool disable_baseline_locked;
    int32_t disable_actual_step;
    bool post_disable_recheck_pending;
    uint32_t last_stop_ms;

    /* 顺序戳门禁与滚动计数 */
    uint32_t min_allowed_order;
    uint32_t rpdo_allowed_order;
    bool rpdo_seq_init;
    uint8_t last_rpdo_seq;

    /* 双时间戳看门狗与心跳重锚 */
    bool can_session_active;
    bool hb_synced;
    bool hb_reanchor_pending;
    uint8_t last_hb_seq;
    uint8_t hb_reanchor_seq;
    uint32_t hb_reanchor_ms;
    uint32_t t_sess_ms;
    uint32_t t_rpdo_ms;

    /* QUICK_STOP 减速与零速保持计时 */
    uint32_t qstop_start_ms;
    uint32_t qstop_zero_since_ms;
    bool qstop_zero_active;

    /* 硬限位回读配置 B 状态与活动故障位图 */
    bool hard_limit_fb_enabled;
    bool pb13_low;
    uint16_t pb13_high_ms;
    uint32_t fault_bitmap;
    uint8_t tx_seq;
} SlaveStepper_t;

/* 轨 1：常驻实时 21 样展开停稳滑窗 */
void StepperStandstill_Reset(StepperStandstillWin_t *win);
void StepperStandstill_Push1ms(StepperStandstillWin_t *win, uint16_t raw16, uint32_t now_ms);
bool StepperStandstill_IsQuiet(const StepperStandstillWin_t *win);

/* 轨 2：512 样触发冻结展开缓冲与精确秩右删失分位数统计 */
void StepperDiag_Init(StepperDiagFreezeBuf_t *buf);
void StepperDiag_Push1ms(StepperDiagFreezeBuf_t *buf, uint16_t raw16,
                         uint32_t now_ms, uint32_t sample_us);
bool StepperDiag_Trigger(StepperDiagFreezeBuf_t *buf, uint32_t trig_us);
void StepperDiag_EvalSettle(const StepperDiagFreezeBuf_t *buf, StepperSettleSample_t *out);
void StepperDiag_ComputeQuantile(const StepperSettleSample_t *samples, size_t count,
                                 uint16_t q_permille, uint32_t *scratch_obs,
                                 size_t scratch_cap, StepperQuantileResult_t *out);

/* 步进从站状态机接口 */
void SlaveStepper_Init(SlaveStepper_t *st, bool hard_limit_fb_enabled);

/* 1 ms 周期入口：更新展开停稳窗、断电滑行监控、PB13 电平轮询与 QUICK_STOP 停稳结案 */
void SlaveStepper_On1msSample(SlaveStepper_t *st, BspSafetyGuard_t *guard,
                              CanF4Core_t *can_core, uint16_t raw16,
                              int32_t actual_step, bool pb13_low, uint32_t now_ms);

/* 同拍先判看门狗（301 ms 会话狗无条件抢占，51 ms 运动狗进 QUICK_STOP） */
void SlaveStepper_CheckWatchdogs(SlaveStepper_t *st, BspSafetyGuard_t *guard,
                                 CanF4Core_t *can_core, uint32_t now_ms);

/* 10 ms 控制拍推进（含 QUICK_STOP -200 Hz/10ms 减速与高速端点硬保护） */
void SlaveStepper_On10msControlTick(SlaveStepper_t *st, BspSafetyGuard_t *guard,
                                    CanF4Core_t *can_core, uint32_t now_ms);

/* 安全槽 0x000 帧处理（不刷任何看门狗，ESTOP_LATCH / SAFE_DISABLE） */
bool SlaveStepper_OnEstopFrame(SlaveStepper_t *st, BspSafetyGuard_t *guard,
                               CanF4Core_t *can_core, const uint8_t *data,
                               uint8_t dlc, uint32_t rx_order_seq, uint32_t now_ms);

/* 普通 RX 帧分发（0x700 / 0x302 / 0x202，自动拦截过期 rx_order_seq） */
bool SlaveStepper_OnCanRx(SlaveStepper_t *st, BspSafetyGuard_t *guard,
                          CanF4Core_t *can_core, uint16_t can_id,
                          const uint8_t *data, uint8_t dlc,
                          uint32_t rx_order_seq, uint32_t now_ms);

/* 外部故障注入（Bus-Off / RX 溢出 / TIM5 / 编码器 / 回零超时 / 丢步致命） */
void SlaveStepper_OnFault(SlaveStepper_t *st, BspSafetyGuard_t *guard,
                          CanF4Core_t *can_core, uint32_t fault_bit,
                          MotionCan_FaultCode_t fault_code, uint16_t aux_value,
                          bool clear_homed, uint32_t now_ms);

/* 回零静置四项通过后的最终原子提交复核（被安全 ISR 抢占则拒绝置零并保持 homed=false） */
bool SlaveStepper_TryCommitHomingDone(SlaveStepper_t *st, const BspSafetyGuard_t *guard,
                                      uint32_t entry_safety_gen, uint32_t now_ms);

/* 同步 CAN Bus-Off 恢复后的顺序戳门禁 */
void SlaveStepper_AdvanceOrderGate(SlaveStepper_t *st, uint32_t min_allowed_order);

#endif
