#include "bsp_safety_f4_core.h"

#include <stddef.h>

static void call_force_stop(BspStepperLeaseState_t *hw, const BspSafetyPort_t *port)
{
    if (hw != NULL)
    {
        hw->pwm_running = false;
        hw->en_active = false;
        hw->lease_steps = 0U;
        hw->stall_ms_acc = 0U;
    }
    if ((port != NULL) && (port->force_stop_hw != NULL))
    {
        port->force_stop_hw(port->ctx);
    }
}

static void call_stop_pwm_keep_en(BspStepperLeaseState_t *hw, const BspSafetyPort_t *port)
{
    if (hw != NULL)
    {
        hw->pwm_running = false;
        hw->lease_steps = 0U;
        hw->stall_ms_acc = 0U;
    }
    if ((port != NULL) && (port->stop_pwm_keep_en != NULL))
    {
        port->stop_pwm_keep_en(port->ctx);
    }
}

void BspSafety_Init(BspSafetyGuard_t *guard, BspStepperLeaseState_t *hw)
{
    if (guard != NULL)
    {
        guard->safety_inhibit = true;
        guard->safety_gen = 1U;
        guard->estop_latch_pending = false;
        guard->estop_level_active = false;
        guard->rx_overflow_pending = false;
        guard->tim5_overrun_latched = false;
        guard->tim5_stall_latched = false;
        guard->tim5_miss_latched = false;
        guard->last_estop_src = 0U;
    }
    if (hw != NULL)
    {
        hw->cmd_step = 0;
        hw->lease_steps = 0U;
        hw->active_period_us = 0U;
        hw->expected_cc1_cyc = 0U;
        hw->pwm_running = false;
        hw->en_active = false;
        hw->active_dir = BSP_STEPPER_DIR_FWD;
        hw->normal_lease_exhausted = false;
        hw->stall_ms_acc = 0U;
    }
}

void BspSafety_OnEvent(BspSafetyGuard_t *guard, BspStepperLeaseState_t *hw,
                       const BspSafetyPort_t *port, BspSafetyEvent_t event,
                       uint8_t estop_src)
{
    if (guard == NULL)
    {
        return;
    }

    /* 先立即执行硬件封波，再锁存屏障与递增代次号 */
    call_force_stop(hw, port);
    if (hw != NULL)
    {
        hw->normal_lease_exhausted = false;
    }

    guard->safety_inhibit = true;
    guard->safety_gen += 1U;

    switch (event)
    {
    case BSP_SAFETY_EVT_ESTOP_LATCH:
        guard->estop_latch_pending = true;
        guard->estop_level_active = true;
        guard->last_estop_src = estop_src;
        break;

    case BSP_SAFETY_EVT_SAFE_DISABLE:
        /* 仅清急停有效电平，绝不覆盖已有粘性 estop_latch_pending */
        guard->estop_level_active = false;
        break;

    case BSP_SAFETY_EVT_RX_OVERFLOW:
        guard->rx_overflow_pending = true;
        break;

    case BSP_SAFETY_EVT_TIM5_OVERRUN:
        guard->tim5_overrun_latched = true;
        break;

    case BSP_SAFETY_EVT_TIM5_STALL:
        guard->tim5_stall_latched = true;
        break;

    case BSP_SAFETY_EVT_TIM5_MISS:
        guard->tim5_miss_latched = true;
        break;

    case BSP_SAFETY_EVT_HARD_LIMIT:
    case BSP_SAFETY_EVT_ILLEGAL_ORIGIN:
    case BSP_SAFETY_EVT_BUS_OFF:
    default:
        break;
    }
}

void BspSafety_ClearPendingFlags(BspSafetyGuard_t *guard, bool clear_estop_latch,
                                 bool clear_rx_overflow, bool clear_tim5_faults)
{
    if (guard == NULL)
    {
        return;
    }
    if (clear_estop_latch)
    {
        guard->estop_latch_pending = false;
    }
    if (clear_rx_overflow)
    {
        guard->rx_overflow_pending = false;
    }
    if (clear_tim5_faults)
    {
        guard->tim5_overrun_latched = false;
        guard->tim5_stall_latched = false;
        guard->tim5_miss_latched = false;
    }
}

bool BspSafety_HasAnyTim5Fault(const BspSafetyGuard_t *guard)
{
    if (guard == NULL)
    {
        return true;
    }
    return guard->tim5_overrun_latched ||
           guard->tim5_stall_latched ||
           guard->tim5_miss_latched;
}

bool BspSafety_TryReleaseInhibit(BspSafetyGuard_t *guard, uint32_t expected_gen,
                                 bool hw_clear_ok)
{
    if ((guard == NULL) || !hw_clear_ok)
    {
        return false;
    }
    if (guard->safety_gen != expected_gen)
    {
        return false;
    }
    if (guard->estop_latch_pending ||
        guard->estop_level_active ||
        guard->rx_overflow_pending ||
        BspSafety_HasAnyTim5Fault(guard))
    {
        return false;
    }
    guard->safety_inhibit = false;
    return true;
}

bool BspSafety_CommitLease(BspSafetyGuard_t *guard, BspStepperLeaseState_t *hw,
                           const BspSafetyPort_t *port, uint32_t expected_gen,
                           const BspStepperHw_Cmd_t *cmd)
{
    if ((guard == NULL) || (hw == NULL) || (cmd == NULL))
    {
        return false;
    }
    if (guard->safety_inhibit || (guard->safety_gen != expected_gen) || !cmd->en_out)
    {
        call_force_stop(hw, port);
        return false;
    }
    hw->en_active = true;
    hw->active_dir = cmd->dir_out;

    const int32_t rem = (cmd->dir_out == BSP_STEPPER_DIR_FWD) ? (cmd->stop_cmd_step - hw->cmd_step) : (hw->cmd_step - cmd->stop_cmd_step);
    if ((rem <= 0) || cmd->max_lease_steps == 0U)
    {
        call_stop_pwm_keep_en(hw, port);
        return true;
    }

    const uint16_t lease = (rem > (int32_t)cmd->max_lease_steps) ? cmd->max_lease_steps : (uint16_t)rem;
    hw->lease_steps = lease;
    hw->active_period_us = (uint16_t)(cmd->arr + 1U);
    hw->pwm_running = true;
    hw->normal_lease_exhausted = false;
    hw->stall_ms_acc = 0U;

    if ((port != NULL) && (port->apply_lease_hw != NULL))
    {
        port->apply_lease_hw(port->ctx, cmd, lease);
    }
    return true;
}

bool BspSafety_OnTim5Cc1Isr(BspSafetyGuard_t *guard, BspStepperLeaseState_t *hw,
                            const BspSafetyPort_t *port, uint32_t now_cyc,
                            uint16_t frozen_cnt)
{
    if ((guard == NULL) || (hw == NULL))
    {
        return false;
    }
    if (!hw->pwm_running || (hw->lease_steps == 0U))
    {
        return false;
    }

    const uint32_t min_period = (uint32_t)BSP_SAFETY_TIM5_CCR1_US + BSP_SAFETY_TIM5_MARGIN_US;
    if ((uint32_t)hw->active_period_us <= min_period)
    {
        BspSafety_OnEvent(guard, hw, port, BSP_SAFETY_EVT_TIM5_OVERRUN, 0U);
        return false;
    }

    /* 32-bit 周期域模减，天然抗 DWT->CYCCNT 0xFFFFFFFF -> 0 回绕 */
    const int32_t lateness_cyc = (int32_t)(now_cyc - hw->expected_cc1_cyc);
    const int32_t deadline_cyc =
        (int32_t)(((uint32_t)hw->active_period_us - min_period) * BSP_SAFETY_CYC_PER_US);

    if (lateness_cyc >= deadline_cyc)
    {
        BspSafety_OnEvent(guard, hw, port, BSP_SAFETY_EVT_TIM5_OVERRUN, 0U);
        return false;
    }

    /* 正常脉冲入账 */
    if (hw->active_dir == BSP_STEPPER_DIR_FWD)
    {
        hw->cmd_step += 1;
    }
    else
    {
        hw->cmd_step -= 1;
    }
    hw->lease_steps -= 1U;
    hw->stall_ms_acc = 0U;

    if (hw->lease_steps == 0U)
    {
        /* 末脉需确保冻结计数 >= CCR1，否则说明多脉越界 */
        if (frozen_cnt < BSP_SAFETY_TIM5_CCR1_US)
        {
            BspSafety_OnEvent(guard, hw, port, BSP_SAFETY_EVT_TIM5_OVERRUN, 0U);
            return false;
        }
        call_stop_pwm_keep_en(hw, port);
        hw->normal_lease_exhausted = true;
        return true;
    }

    /* 推进下一拍期望 CC1IF 周期域时标 */
    hw->expected_cc1_cyc += (uint32_t)hw->active_period_us * BSP_SAFETY_CYC_PER_US;
    return true;
}

bool BspSafety_On1msStallCheck(BspSafetyGuard_t *guard, BspStepperLeaseState_t *hw,
                               const BspSafetyPort_t *port, bool cc1_seen_this_ms)
{
    if ((guard == NULL) || (hw == NULL))
    {
        return false;
    }
    if (!hw->pwm_running)
    {
        hw->stall_ms_acc = 0U;
        return true;
    }
    if (cc1_seen_this_ms)
    {
        hw->stall_ms_acc = 0U;
        return true;
    }

    hw->stall_ms_acc += 1U;
    if (hw->stall_ms_acc >= BSP_SAFETY_TIM5_STALL_MS)
    {
        BspSafety_OnEvent(guard, hw, port, BSP_SAFETY_EVT_TIM5_STALL, 0U);
        return false;
    }
    return true;
}
