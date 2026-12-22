#ifndef BSP_SAFETY_F4_CORE_H
#define BSP_SAFETY_F4_CORE_H

#include <stdbool.h>
#include <stdint.h>

/* 步进电机输出方向常量（PA4=0 正向朝电机，PA4=1 反向朝手轮原点） */
#define BSP_STEPPER_DIR_FWD         (0U)
#define BSP_STEPPER_DIR_REV         (1U)

/* F405 TIM5 脉冲与 DWT CYCCNT（168 MHz 同源 SYSCLK）周期域常量 */
#define BSP_SAFETY_CYC_PER_US       (168U)
#define BSP_SAFETY_TIM5_CCR1_US     (10U)
#define BSP_SAFETY_TIM5_MARGIN_US   (10U)
#define BSP_SAFETY_TIM5_STALL_MS    (15U)

/* 安全屏障事件类型 */
typedef enum
{
    BSP_SAFETY_EVT_ESTOP_LATCH = 0U,   /* 0x000 急停锁存 */
    BSP_SAFETY_EVT_SAFE_DISABLE = 1U,  /* 0x000 安全封波（清电平，不覆盖粘性锁存） */
    BSP_SAFETY_EVT_HARD_LIMIT = 2U,    /* 硬限位触发（配置 B PB13） */
    BSP_SAFETY_EVT_ILLEGAL_ORIGIN = 3U,/* 非回零态非法撞原点 */
    BSP_SAFETY_EVT_BUS_OFF = 4U,       /* bxCAN Bus-Off */
    BSP_SAFETY_EVT_RX_OVERFLOW = 5U,   /* 联机态硬件 FOVR0 或软件 RX FIFO 溢出 */
    BSP_SAFETY_EVT_TIM5_OVERRUN = 6U,  /* TIM5 CC1IF 迟到或末脉越界 */
    BSP_SAFETY_EVT_TIM5_STALL = 7U,    /* TIM5 运行态 1 ms 轮询停摆 >= 15 ms */
    BSP_SAFETY_EVT_TIM5_MISS = 8U      /* 10 ms 辅助脉冲计数连续偏低 */
} BspSafetyEvent_t;

/* 跨层硬件输出命令结构（定义于 Bsp 层，由 App 映射提交，防止 Bsp 反向依赖 App） */
typedef struct
{
    bool en_out;              /* 目标使能电平（true=拉高 PB2 带电，false=拉低断电） */
    uint8_t dir_out;          /* 目标方向（BSP_STEPPER_DIR_FWD / BSP_STEPPER_DIR_REV） */
    uint16_t arr;             /* TIM5 自动重载值（1 MHz 计数，周期 = arr + 1 us） */
    uint16_t ccr1;            /* TIM5 固定高脉宽比较值（默认 10 us） */
    int32_t stop_cmd_step;    /* 本拍允许发步的指令步数硬止点 */
    uint16_t max_lease_steps; /* 本拍单次租约步数上限（防主循环停摆飞车） */
} BspStepperHw_Cmd_t;

/* 粘性安全屏障状态（ISR 与主循环共享，访问须受短临界区保护） */
typedef struct
{
    bool safety_inhibit;       /* 上电初值 true，仅唯一解锁入口可清零 */
    uint32_t safety_gen;       /* 单调递增安全代次号，上电初值 1，任意安全事件递增 */
    bool estop_latch_pending;  /* 粘性急停锁存标志，绝不被 SAFE_DISABLE 覆盖 */
    bool estop_level_active;   /* 当前急停有效电平（ESTOP_LATCH 置 true，SAFE_DISABLE 置 false） */
    bool rx_overflow_pending;  /* 接收溢出未结案标志 */
    bool tim5_overrun_latched; /* TIM5 迟到/越界锁存标志 */
    bool tim5_stall_latched;   /* TIM5 停摆锁存标志 */
    bool tim5_miss_latched;    /* TIM5 漏计锁存标志 */
    uint8_t last_estop_src;    /* 最近一次合法急停来源节点号 */
} BspSafetyGuard_t;

/* TIM5 实时步数租约与周期域截止状态 */
typedef struct
{
    int32_t cmd_step;             /* 实时已发出脉冲对应的指令步数 */
    uint16_t lease_steps;         /* 当前剩余脉冲租约步数 */
    uint16_t active_period_us;    /* 当前生效 PWM 周期（us，= arr + 1） */
    uint32_t expected_cc1_cyc;    /* 下一拍 CC1IF 期望触发的 32-bit CYCCNT 时标 */
    bool pwm_running;             /* TIM5 发波运行态 */
    bool en_active;               /* PB2 带电状态 */
    uint8_t active_dir;           /* 当前输出方向 */
    bool normal_lease_exhausted;  /* 正常租约耗尽且末脉无异常结清标志 */
    uint16_t stall_ms_acc;        /* 运行态连续无 CC1IF 毫秒累计 */
} BspStepperLeaseState_t;

/* 硬件执行回调接口（解耦寄存器操作与纯 C 核心逻辑） */
typedef struct
{
    void *ctx;
    void (*force_stop_hw)(void *ctx);
    void (*stop_pwm_keep_en)(void *ctx);
    void (*apply_lease_hw)(void *ctx, const BspStepperHw_Cmd_t *cmd, uint16_t lease_steps);
} BspSafetyPort_t;

void BspSafety_Init(BspSafetyGuard_t *guard, BspStepperLeaseState_t *hw);

void BspSafety_OnEvent(BspSafetyGuard_t *guard, BspStepperLeaseState_t *hw,
                       const BspSafetyPort_t *port, BspSafetyEvent_t event,
                       uint8_t estop_src);

void BspSafety_ClearPendingFlags(BspSafetyGuard_t *guard, bool clear_estop_latch,
                                 bool clear_rx_overflow, bool clear_tim5_faults);

bool BspSafety_HasAnyTim5Fault(const BspSafetyGuard_t *guard);

/* 唯一安全总闸解锁入口（由调用方保证在 < 5 us 短临界区内执行） */
bool BspSafety_TryReleaseInhibit(BspSafetyGuard_t *guard, uint32_t expected_gen,
                                 bool hw_clear_ok);

/* 实时 cmd_step 原子租约交接入口（由调用方保证在 < 5 us 短临界区内执行） */
bool BspSafety_CommitLease(BspSafetyGuard_t *guard, BspStepperLeaseState_t *hw,
                           const BspSafetyPort_t *port, uint32_t expected_gen,
                           const BspStepperHw_Cmd_t *cmd);

/* TIM5 CC1IF 中断逻辑：32-bit CYCCNT 周期域截止校验、步数入账与租约递减 */
bool BspSafety_OnTim5Cc1Isr(BspSafetyGuard_t *guard, BspStepperLeaseState_t *hw,
                            const BspSafetyPort_t *port, uint32_t now_cyc,
                            uint16_t frozen_cnt);

/* 1 ms 轮询 TIM5 单停摆检测（运行态连续 >= 15 ms 无 CC1IF 即断电锁存） */
bool BspSafety_On1msStallCheck(BspSafetyGuard_t *guard, BspStepperLeaseState_t *hw,
                               const BspSafetyPort_t *port, bool cc1_seen_this_ms);

#endif
