#include "bsp_stepper_hw.h"

#include <stddef.h>
#include "main.h"
#include "tim.h"
#include "iwdg.h"

/* 共享结构的全部访问均以 PRIMASK 与编译器屏障串行化。 */
static BspSafetyGuard_t guard;
static BspStepperLeaseState_t motor;
static volatile uint32_t events, trigger_count, trigger_cycle;
static bool feedback_enabled, home_active, pulse_seen;
static uint16_t requested_us;
static uint32_t next_rise_cycle;
static bool spacing_pending;
static uint16_t off_raw;
static int32_t off_step;
static bool off_sample_valid;

uint32_t StepperHw_Lock(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return mask;
}

void StepperHw_Unlock(uint32_t mask)
{
    __DMB();
    __set_PRIMASK(mask);
}

uint32_t StepperHw_Millis(void) { return HAL_GetTick(); }
void StepperHw_Feed(void) { (void)HAL_IWDG_Refresh(&hiwdg); }

void StepperHw_EarlyOff(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIOB->BSRR = (GPIO_PIN_2 | GPIO_PIN_1) << 16U;
    GPIOB->MODER = (GPIOB->MODER & ~0x3CU) | 0x14U;
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIOA->BSRR = GPIO_PIN_0 << 16U;
    GPIOA->MODER = (GPIOA->MODER & ~3U) | 1U;
}

static bool hard_low(void)
{
    return feedback_enabled && !(GPIOB->IDR & GPIO_PIN_13);
}

static void stop_timer(void)
{
    TIM5->CR1 &= ~TIM_CR1_CEN;
    TIM5->CCER &= ~TIM_CCER_CC1E;
}

static void clear_compare(void)
{
    TIM5->SR = ~((uint32_t)TIM_SR_CC1IF);
    NVIC_ClearPendingIRQ(TIM5_IRQn);
}

static void off_locked(void)
{
    GPIOB->BSRR = GPIO_PIN_2 << 16U;
    stop_timer();
    if (motor.en_active) {
        off_step = motor.cmd_step;
        off_raw = (uint16_t)TIM1->CNT;
        /* 先失能再结算。比较已经发生或上升沿已发但尚在高电平时，
           脉冲尚未由中断入账。跨周期积压无法可靠恢复，锁存异常。 */
        if (motor.pwm_running) {
            bool pending = (TIM5->SR & TIM_SR_CC1IF) != 0U;
            bool high = TIM5->CNT < BSP_SAFETY_TIM5_CCR1_US;
            int32_t late = (int32_t)(DWT->CYCCNT - motor.expected_cc1_cyc);
            int32_t limit = ((int32_t)motor.active_period_us - 20) * (int32_t)BSP_SAFETY_CYC_PER_US;
            if ((pending && high) || late >= limit) {
                events |= 1UL << BSP_SAFETY_EVT_TIM5_OVERRUN;
                guard.tim5_overrun_latched = true;
                guard.safety_gen++;
            } else if (pending || high) {
                off_step += motor.active_dir == BSP_STEPPER_DIR_FWD ? 1 : -1;
                motor.cmd_step = off_step;
            }
        }
        off_sample_valid = true;
    }
    clear_compare();
    spacing_pending = false;
    motor.en_active = motor.pwm_running = motor.normal_lease_exhausted = false;
    motor.lease_steps = 0U;
    home_active = false;
    guard.safety_inhibit = true;
}

StepperSample_t StepperHw_Disable(void)
{
    StepperSample_t s = {0};
    uint32_t mask = StepperHw_Lock();
    off_locked();
    s.raw16 = off_raw;
    s.cmd_step = off_step;
    StepperHw_Unlock(mask);
    return s;
}

bool StepperHw_SettleStep(uint32_t gen, int32_t step)
{
    uint32_t mask = StepperHw_Lock();
    bool ok = gen == guard.safety_gen && !guard.safety_inhibit && !motor.pwm_running && motor.en_active;
    if (ok) { motor.cmd_step = step; }
    StepperHw_Unlock(mask);
    return ok;
}

void StepperHw_Off(void)
{
    uint32_t mask = StepperHw_Lock();
    off_locked();
    StepperHw_Unlock(mask);
}

static void trip_locked(BspSafetyEvent_t event, uint8_t source)
{
    GPIOB->BSRR = GPIO_PIN_2 << 16U;
    uint32_t edge = DWT->CYCCNT;
    off_locked();
    if (event == BSP_SAFETY_EVT_ESTOP_LATCH || event == BSP_SAFETY_EVT_SAFE_DISABLE) {
        if (!(events & 3U)) { trigger_cycle = edge; trigger_count++; }
    }
    BspSafety_OnEvent(&guard, &motor, NULL, event, source);
    events |= 1UL << event;
}

void StepperHw_Trip(BspSafetyEvent_t event, uint8_t source)
{
    uint32_t mask = StepperHw_Lock();
    trip_locked(event, source);
    StepperHw_Unlock(mask);
}

void StepperHw_EndHome(void)
{
    uint32_t mask = StepperHw_Lock();
    home_active = false;
    if (motor.en_active && motor.active_dir == BSP_STEPPER_DIR_REV &&
        ((GPIOB->IDR | EXTI->PR) & GPIO_PIN_12)) {
        trip_locked(BSP_SAFETY_EVT_ILLEGAL_ORIGIN, 0U);
    }
    StepperHw_Unlock(mask);
}

uint32_t StepperHw_TakeEvents(BspSafetyGuard_t *snapshot, StepperSample_t *off, bool *valid)
{
    uint32_t mask = StepperHw_Lock();
    uint32_t pending = events;
    *snapshot = guard;
    off->raw16 = off_raw;
    off->cmd_step = off_step;
    *valid = off_sample_valid;
    off_sample_valid = false;
    events = 0U;
    StepperHw_Unlock(mask);
    return pending;
}

bool StepperHw_Init(bool feedback)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    uint32_t start = DWT->CYCCNT;
    uint32_t mask = StepperHw_Lock();
    BspSafety_Init(&guard, &motor);
    feedback_enabled = feedback;
    if (!feedback) { EXTI->IMR &= ~EXTI_IMR_MR13; }
    GPIOA->PUPDR = (GPIOA->PUPDR & ~3U) | 2U;
    TIM5->CR1 = TIM_CR1_ARPE | TIM_CR1_URS;
    TIM5->CCMR1 |= TIM_CCMR1_OC1PE;
    TIM5->DIER = TIM_DIER_CC1IE;
    off_locked();
    if (hard_low()) { trip_locked(BSP_SAFETY_EVT_HARD_LIMIT, 0U); }
    StepperHw_Unlock(mask);
    if (HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL) != HAL_OK ||
        DWT->CYCCNT == start || SystemCoreClock != 168000000U) { return false; }
    GPIOB->BSRR = GPIO_PIN_1;
    return true;
}

void StepperHw_Exti(void)
{
    uint32_t mask = StepperHw_Lock();
    uint32_t pending = EXTI->PR & (GPIO_PIN_12 | GPIO_PIN_13);
    EXTI->PR = pending;
    if (feedback_enabled && (pending & GPIO_PIN_13)) {
        trip_locked(BSP_SAFETY_EVT_HARD_LIMIT, 0U);
    }
    if ((pending & GPIO_PIN_12) && motor.en_active && !home_active) {
        trip_locked(BSP_SAFETY_EVT_ILLEGAL_ORIGIN, 0U);
    }
    StepperHw_Unlock(mask);
}

StepperSample_t StepperHw_Sample(void)
{
    StepperSample_t s;
    uint32_t mask = StepperHw_Lock();
    s.cmd_step = motor.cmd_step;
    __DMB();
    s.raw16 = (uint16_t)TIM1->CNT;
    s.cycle = DWT->CYCCNT;
    s.origin = (GPIOB->IDR & GPIO_PIN_12) != 0U;
    s.hard_low = hard_low();
    s.running = motor.pwm_running;
    s.trigger_cycle = trigger_cycle;
    s.trigger_count = trigger_count;
    StepperHw_Unlock(mask);
    return s;
}

StepperStop_t StepperHw_Freeze(void)
{
    StepperStop_t s;
    uint32_t mask = StepperHw_Lock();
    s.running = (TIM5->CR1 & TIM_CR1_CEN) != 0U;
    s.exhausted = motor.normal_lease_exhausted;
    __DMB();
    stop_timer();
    s.count = (uint16_t)TIM5->CNT;
    s.pending = (TIM5->SR & TIM_SR_CC1IF) != 0U;
    s.cycle = DWT->CYCCNT;
    clear_compare();
    s.guard = guard;
    s.expected = motor.expected_cc1_cyc;
    s.period_us = motor.active_period_us;
    s.step = motor.cmd_step;
    motor.pwm_running = false;
    motor.lease_steps = 0U;
    StepperHw_Unlock(mask);
    return s;
}

void StepperHw_Hold(void)
{
    uint32_t mask = StepperHw_Lock();
    /* 高脉冲由比较中断收尾，避免在高电平中间截断或丢账。 */
    if (motor.pwm_running) {
        /* 冻结后判定高脉冲或已挂起比较事件，避免读 CNT 后回绕多出一步。 */
        TIM5->CR1 &= ~TIM_CR1_CEN;
        if (TIM5->CNT < BSP_SAFETY_TIM5_CCR1_US || (TIM5->SR & TIM_SR_CC1IF)) {
            motor.lease_steps = 1U;
            TIM5->CR1 |= TIM_CR1_CEN;
        } else {
            stop_timer();
            clear_compare();
            motor.pwm_running = false;
            motor.lease_steps = 0U;
        }
    }
    StepperHw_Unlock(mask);
}

const BspSafetyGuard_t *StepperHw_LockedGuard(void) { return &guard; }
void StepperHw_ZeroLocked(void) { off_locked(); motor.cmd_step = 0; }

bool StepperHw_Reset(uint32_t gen)
{
    uint32_t mask = StepperHw_Lock();
    bool ok = gen == guard.safety_gen && !events && !hard_low() && !guard.estop_level_active;
    if (ok) { BspSafety_ClearPendingFlags(&guard, true, true, true); }
    StepperHw_Unlock(mask);
    return ok;
}

bool StepperHw_Arm(uint32_t gen, int32_t step, bool homing)
{
    uint32_t mask = StepperHw_Lock();
    bool ok = BspSafety_TryReleaseInhibit(&guard, gen, !events && !motor.en_active && !hard_low());
    if (ok) {
        motor.cmd_step = step;
        off_sample_valid = false;
        motor.en_active = true;
        home_active = homing;
        GPIOB->BSRR = GPIO_PIN_2;
    }
    StepperHw_Unlock(mask);
    return ok;
}

bool StepperHw_Apply(uint32_t gen, const BspStepperHw_Cmd_t *cmd)
{
    uint32_t mask = StepperHw_Lock();
    bool running = motor.pwm_running;
    uint16_t period = motor.active_period_us, stall = motor.stall_ms_acc;
    if (guard.safety_gen != gen || guard.safety_inhibit || !motor.en_active || hard_low() ||
        !cmd->en_out || (running && cmd->dir_out != motor.active_dir)) {
        off_locked();
        StepperHw_Unlock(mask);
        return false;
    }
    if (!running) {
        GPIOA->BSRR = cmd->dir_out ? GPIO_PIN_4 : (GPIO_PIN_4 << 16U);
        uint32_t start = DWT->CYCCNT;
        StepperHw_Unlock(mask);
        while ((uint32_t)(DWT->CYCCNT - start) < 10U * BSP_SAFETY_CYC_PER_US) { }
        mask = StepperHw_Lock();
    }
    if (hard_low() || !BspSafety_CommitLease(&guard, &motor, NULL, gen, cmd)) {
        off_locked();
        StepperHw_Unlock(mask);
        return false;
    }
    requested_us = motor.active_period_us;
    if (running) {
        /* 续租不得清除连续停摆时间，影子 ARR 只在比较中断写入。 */
        motor.active_period_us = period;
        motor.stall_ms_acc = stall;
        if (!motor.pwm_running) {
            motor.pwm_running = true;
            StepperHw_Hold();
        }
    } else if (motor.pwm_running) {
        TIM5->ARR = cmd->arr;
        TIM5->CCR1 = cmd->ccr1;
        TIM5->EGR = TIM_EGR_UG;
        clear_compare();
        /* 租约提前耗尽时先补足上一脉冲剩余低电平，禁止续租变成额外加速。 */
        uint32_t start = DWT->CYCCNT;
        int32_t gap = (int32_t)(next_rise_cycle - start);
        uint32_t delay_us = 0U;
        if (spacing_pending && gap > 0) {
            delay_us = ((uint32_t)gap + BSP_SAFETY_CYC_PER_US - 1U) / BSP_SAFETY_CYC_PER_US;
            if (delay_us + cmd->ccr1 >= requested_us) {
                TIM5->ARR = delay_us + cmd->ccr1;
                TIM5->EGR = TIM_EGR_UG;
                TIM5->CNT = cmd->ccr1 + 1U;
                TIM5->ARR = cmd->arr;
            } else { TIM5->CNT = requested_us - delay_us; }
        }
        spacing_pending = false;
        motor.expected_cc1_cyc = start + (delay_us + cmd->ccr1) * BSP_SAFETY_CYC_PER_US;
        TIM5->CCER |= TIM_CCER_CC1E;
        TIM5->CR1 |= TIM_CR1_CEN;
    }
    StepperHw_Unlock(mask);
    return true;
}

void StepperHw_Irq(void)
{
    uint32_t mask = StepperHw_Lock();
    if ((TIM5->SR & TIM_SR_CC1IF) && motor.pwm_running) {
        if (motor.lease_steps == 1U) { stop_timer(); }
        uint16_t count = (uint16_t)TIM5->CNT;
        uint32_t now = DWT->CYCCNT;
        TIM5->SR = ~((uint32_t)TIM_SR_CC1IF);
        if (!BspSafety_OnTim5Cc1Isr(&guard, &motor, NULL, now, count)) {
            trip_locked(BSP_SAFETY_EVT_TIM5_OVERRUN, 0U);
        } else {
            pulse_seen = true;
            if (!motor.pwm_running) {
                next_rise_cycle = motor.expected_cc1_cyc +
                    (motor.active_period_us - BSP_SAFETY_TIM5_CCR1_US) * BSP_SAFETY_CYC_PER_US;
                spacing_pending = true;
            } else {
                TIM5->ARR = requested_us - 1U;
                motor.active_period_us = requested_us;
            }
        }
    } else { clear_compare(); }
    StepperHw_Unlock(mask);
}

void StepperHw_CheckPulse(uint32_t elapsed_ms)
{
    uint32_t mask = StepperHw_Lock();
    if (spacing_pending && (int32_t)(DWT->CYCCNT - next_rise_cycle) >= 0) { spacing_pending = false; }
    if (hard_low() && motor.en_active) {
        trip_locked(BSP_SAFETY_EVT_HARD_LIMIT, 0U);
    } else if (motor.pwm_running && elapsed_ms > 1U) {
        trip_locked(BSP_SAFETY_EVT_TIM5_MISS, 0U);
    } else if (!BspSafety_On1msStallCheck(&guard, &motor, NULL, pulse_seen)) {
        trip_locked(BSP_SAFETY_EVT_TIM5_STALL, 0U);
    }
    pulse_seen = false;
    StepperHw_Unlock(mask);
}
