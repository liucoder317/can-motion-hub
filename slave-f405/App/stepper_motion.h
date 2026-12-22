#ifndef STEPPER_MOTION_H
#define STEPPER_MOTION_H

#include <stdbool.h>
#include <stdint.h>

#include "motion_can_proto.h"
#include "stepper_cfg.h"

/* 步进运动方向常量（与 Bsp 层保持数值一致，避免反向依赖） */
#define STEPPER_DIR_FWD (0U)
#define STEPPER_DIR_REV (1U)

/* 回零四子阶段 */
typedef enum
{
    STEPPER_HOME_IDLE = 0U,
    STEPPER_HOME_PRE_BACKOFF = 1U,
    STEPPER_HOME_SEEK1 = 2U,
    STEPPER_HOME_RELEASE_VERIFY = 3U,
    STEPPER_HOME_SEEK2_SETTLE = 4U
} StepperHomePhase_t;

/* 速度护栏单拍输入查询（核心决策纯函数输入） */
typedef struct
{
    bool homed;
    bool closed_loop;        /* true=闭环子模式(0), false=开环子模式(1) */
    uint8_t cur_dir;         /* 当前方向 (STEPPER_DIR_FWD / STEPPER_DIR_REV) */
    uint8_t desired_dir;     /* 目标方向 (STEPPER_DIR_FWD / STEPPER_DIR_REV) */
    uint16_t cur_freq_hz;    /* 当前生效频率 (0 或 500..5000 Hz) */
    uint16_t v_max_hz;       /* 本次限速 (500..5000 Hz) */
    int32_t d_target;        /* 沿 desired_dir 距目标步数 (>= 0) */
    int32_t d_bound_actual;  /* 沿当前方向距物理端点实测余量 (>= 0) */
    int32_t d_bound_cmd;     /* 沿当前方向距物理端点指令余量 (>= 0) */
    bool target_in_deadband; /* 目标已在死区内 */
} StepperSpeedQuery_t;

/* 速度护栏单拍裁决结果 */
typedef struct
{
    bool hard_limit_fault;    /* 命中优先级 1 硬保护 HARD_LIMIT (0x08) */
    bool keep_cur_dir;        /* true=保持当前方向减速, false=采用 desired_dir */
    uint16_t next_freq_hz;    /* 下一拍输出频率 (0 或 500..5000 Hz) */
    uint16_t max_lease_steps; /* 下一拍硬件租约步数上限 */
} StepperSpeedDecision_t;

/* SEEK2 停波前锁存快照（用于三分法脉冲结算） */
typedef struct
{
    bool tim5_fault_any;
    bool safety_inhibit;
    uint32_t safety_gen;
    uint32_t entry_safety_gen;
    bool was_running;
    bool normal_lease_done;
    bool cc1if_set;
    uint16_t frozen_cnt;
    uint16_t ccr1_us;
    uint32_t now_cyc;
    uint32_t expected_cc1_cyc;
    int32_t deadline_cyc;
    int32_t hw_cmd_step;
} StepperSeek2StopSnap_t;

/* SEEK2 停波结算结果 */
typedef struct
{
    bool accepted;       /* true=通过前置安全核查, false=情形 A 拒判 */
    bool tim5_fault;     /* 是否应锁存 INTERNAL 0xFF */
    uint8_t branch;      /* 0=情形 A 拒判, 1=情形 B(0脉未入账), 2=情形 C(保守扣1脉) */
    int32_t c_stop_cons; /* 保守结算后的停波指令步数 */
} StepperSeek2StopResult_t;

/* 编码器展开与三路独立安全监测状态 */
typedef struct
{
    bool initialized;
    uint16_t last_raw16;
    int64_t enc_total_cnt;
    int32_t actual_step;
    int16_t step_err;
    bool step_warn_active;
    int32_t dir_step_acc;
    int32_t dir_enc_step_acc;
    uint8_t dir_acc_dir;
    int32_t stall_step_acc;
    int32_t stall_enc_cnt_acc;
    uint8_t stall_acc_dir;
    uint16_t comp_sat_ms;
} StepperEncMonitor_t;

/* 归纳精确高速减速步数上界与快停硬锁停距 */
int32_t StepperMotion_ComputeShi(uint16_t freq_hz);
int32_t StepperMotion_ComputeDqstop(uint16_t freq_hz);
uint16_t StepperMotion_ComputeVbrakeTgt(int32_t d_steps, uint16_t cur_freq_hz);
uint16_t StepperMotion_ComputeVbrakeBnd(int32_t d_steps, uint16_t cur_freq_hz);
bool StepperMotion_HighSpeedAdmit(int32_t d_bound_worst, uint16_t next_freq_hz);

/* 提速准入双门禁与四级无冲突速度护栏核心裁决 */
void StepperMotion_ComputeSpeedDecision(const StepperSpeedQuery_t *q,
                                        StepperSpeedDecision_t *out);

/* 闭环端点补偿额度耗尽监测（cmd 触硬顶且未入死区持续 200 ms 锁存 0x0A） */
MotionCan_FaultCode_t StepperMotion_UpdateCompSat(StepperEncMonitor_t *mon,
                                                  bool closed_loop,
                                                  bool target_in_deadband,
                                                  uint8_t desired_dir,
                                                  int32_t cmd_step);

/* 编码器 16-bit 模差分展开与三路独立监测 */
void StepperMotion_EncInit(StepperEncMonitor_t *mon, uint16_t raw16);
int32_t StepperMotion_EncCountsToSteps(int64_t total_cnt);
void StepperMotion_EncResetOrigin(StepperEncMonitor_t *mon);
void StepperMotion_EncResetMotionTrackers(StepperEncMonitor_t *mon);
MotionCan_FaultCode_t StepperMotion_EncStep10ms(StepperEncMonitor_t *mon,
                                                uint16_t raw16,
                                                int32_t cmd_step,
                                                int32_t cmd_delta_steps,
                                                uint8_t move_dir,
                                                bool pwm_running,
                                                bool op_enabled_homed,
                                                bool is_homing);

/* 回零对称容限与 SEEK2 三分法停波结算 */
int32_t StepperMotion_HomingTolSteps(int32_t cmd_steps);
void StepperMotion_EvalSeek2Stop(const StepperSeek2StopSnap_t *snap,
                                 StepperSeek2StopResult_t *res);

#endif
