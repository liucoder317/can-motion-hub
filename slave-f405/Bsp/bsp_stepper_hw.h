#ifndef BSP_STEPPER_HW_H
#define BSP_STEPPER_HW_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_safety_f4_core.h"

/* 主循环只消费快照，实时租约和安全屏障归中断与短临界区共同管理。 */
typedef struct {
    int32_t cmd_step;
    uint16_t raw16;
    uint32_t cycle;
    bool origin, hard_low, running;
    uint32_t trigger_cycle, trigger_count;
} StepperSample_t;

typedef struct {
    bool running, exhausted, pending;
    uint16_t count, period_us;
    uint32_t cycle, expected;
    int32_t step;
    BspSafetyGuard_t guard;
} StepperStop_t;

void StepperHw_EarlyOff(void);
bool StepperHw_Init(bool feedback);
void StepperHw_Irq(void);
void StepperHw_Exti(void);
void StepperHw_Trip(BspSafetyEvent_t event, uint8_t source);
uint32_t StepperHw_TakeEvents(BspSafetyGuard_t *snapshot, StepperSample_t *off, bool *valid);
void StepperHw_EndHome(void);
StepperSample_t StepperHw_Sample(void);
StepperStop_t StepperHw_Freeze(void);
void StepperHw_Off(void);
StepperSample_t StepperHw_Disable(void);
bool StepperHw_SettleStep(uint32_t gen, int32_t step);
void StepperHw_Hold(void);
void StepperHw_CheckPulse(uint32_t elapsed_ms);
bool StepperHw_Arm(uint32_t gen, int32_t step, bool homing);
bool StepperHw_Reset(uint32_t gen);
bool StepperHw_Apply(uint32_t gen, const BspStepperHw_Cmd_t *cmd);
uint32_t StepperHw_Lock(void);
void StepperHw_Unlock(uint32_t mask);
const BspSafetyGuard_t *StepperHw_LockedGuard(void);
void StepperHw_ZeroLocked(void);
uint32_t StepperHw_Millis(void);
void StepperHw_Feed(void);

#endif
