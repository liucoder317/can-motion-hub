#include "slave_stepper.h"

#include <string.h>

static int32_t slave_abs_i32(int32_t x)
{
    return (x < 0) ? -x : x;
}

static bool slave_check_window21_quiet(const int32_t *seq21)
{
    int32_t min_v;
    int32_t max_v;
    uint8_t i;

    if (seq21 == NULL)
    {
        return false;
    }

    min_v = seq21[0];
    max_v = seq21[0];
    for (i = 1U; i < STEPPER_STANDSTILL_SAMPLES; ++i)
    {
        if (slave_abs_i32(seq21[i] - seq21[i - 1U]) > STEPPER_STANDSTILL_ADJ_CNT)
        {
            return false;
        }
        if (seq21[i] < min_v)
        {
            min_v = seq21[i];
        }
        if (seq21[i] > max_v)
        {
            max_v = seq21[i];
        }
    }
    return ((max_v - min_v) <= STEPPER_STANDSTILL_P2P_CNT);
}

static void slave_sort_u32(uint32_t *arr, size_t n)
{
    size_t i;

    for (i = 1U; i < n; ++i)
    {
        uint32_t key = arr[i];
        size_t j = i;
        while ((j > 0U) && (arr[j - 1U] > key))
        {
            arr[j] = arr[j - 1U];
            j--;
        }
        arr[j] = key;
    }
}

/* 统一断电出口：解耦首次断电基准锁定（跨整个 PB2==0 周期不覆盖）与新鲜 21 样停稳等待 */
static void slave_enter_power_off(SlaveStepper_t *st, uint32_t now_ms, bool clear_homed)
{
    if (!st->disable_baseline_locked)
    {
        st->disable_actual_step = st->actual_step;
        st->disable_baseline_locked = true;
    }
    if (clear_homed)
    {
        st->homed = false;
    }
    st->pb2_en = false;
    st->cur_freq_hz = 0U;
    st->qstop_zero_active = false;
    st->last_stop_ms = now_ms;
    st->post_disable_recheck_pending = true;
    StepperStandstill_Reset(&st->standstill);
}

static void slave_check_coast_in_power_off(SlaveStepper_t *st)
{
    if ((!st->pb2_en) && st->disable_baseline_locked)
    {
        if (slave_abs_i32(st->actual_step - st->disable_actual_step) > STEPPER_COAST_MAX_STEPS)
        {
            st->homed = false;
        }
    }
}

static void slave_finalize_post_disable_if_quiet(SlaveStepper_t *st)
{
    if ((!st->pb2_en) && st->post_disable_recheck_pending &&
        StepperStandstill_IsQuiet(&st->standstill))
    {
        if ((slave_abs_i32(st->actual_step - st->disable_actual_step) > STEPPER_COAST_MAX_STEPS) ||
            (slave_abs_i32(st->cmd_step - st->actual_step) > STEPPER_COAST_MAX_STEPS))
        {
            st->homed = false;
        }
        st->cmd_step = st->actual_step;
        /* 仅清停稳复核挂起；PB2 仍为 0，严禁解除 disable_baseline_locked */
        st->post_disable_recheck_pending = false;
    }
}

static void slave_latch_fault_internal(SlaveStepper_t *st, BspSafetyGuard_t *guard,
                                       CanF4Core_t *can_core, uint32_t fault_bit,
                                       MotionCan_FaultCode_t fault_code,
                                       uint16_t aux_value, bool clear_homed,
                                       uint32_t now_ms)
{
    st->fault_bitmap |= fault_bit;
    MotionCan_SmSetFaultConditionPresent(&st->sm, true);
    (void)MotionCan_SmOnFault(&st->sm, fault_code);
    slave_enter_power_off(st, now_ms, clear_homed);

    if (guard != NULL)
    {
        guard->safety_inhibit = true;
        guard->safety_gen++;
    }
    if (can_core != NULL)
    {
        (void)CanF4Core_QueueEmcy(can_core, (uint8_t)fault_code,
                                  (uint8_t)MOTION_CAN_SEV_FATAL_LATCH, aux_value);
    }
}

static bool slave_can_reset_all_faults(const SlaveStepper_t *st,
                                       const BspSafetyGuard_t *guard,
                                       const CanF4Core_t *can_core,
                                       uint32_t now_ms)
{
    if ((st->sm.state != MOTION_CAN_STATE_FAULT_LATCHED) || (guard == NULL) || (can_core == NULL))
    {
        return false;
    }

    /* 全局停稳与待发 EMCY 门禁 */
    if (st->pb2_en || (st->cur_freq_hz != 0U) ||
        ((uint32_t)(now_ms - st->last_stop_ms) < STEPPER_FAULT_RESET_HOLD_MS) ||
        st->post_disable_recheck_pending ||
        (!StepperStandstill_IsQuiet(&st->standstill)) ||
        CanF4Core_HasPendingEmcy(can_core))
    {
        return false;
    }

    /* 逐故障消除条件取逻辑或（任一活动故障未消除均拒绝复位） */
    if (((st->fault_bitmap & SLAVE_FAULT_BIT_ESTOP) != 0U) && guard->estop_level_active)
    {
        return false;
    }
    if (((st->fault_bitmap & SLAVE_FAULT_BIT_BUS_OFF) != 0U) &&
        (!CanF4Core_IsBusOffRecovered(can_core)))
    {
        return false;
    }
    if (((st->fault_bitmap & SLAVE_FAULT_BIT_HARD_LIMIT) != 0U) &&
        st->hard_limit_fb_enabled &&
        (st->pb13_low || (st->pb13_high_ms < STEPPER_HARD_LIMIT_RELEASE_MS)))
    {
        return false;
    }
    if (st->hard_limit_fb_enabled && st->pb13_low)
    {
        return false;
    }
    if (CanF4Core_IsOffline(can_core))
    {
        return false;
    }

    return true;
}

static bool slave_handle_heartbeat(SlaveStepper_t *st, const CanF4Core_t *can_core,
                                   const uint8_t *data, uint8_t dlc, uint32_t now_ms)
{
    MotionCan_HeartbeatFrame_t hb;
    uint8_t diff;
    bool in_safe_state;

    if ((can_core != NULL) && CanF4Core_IsOffline(can_core))
    {
        return false;
    }
    if (MotionCan_DecodeHeartbeat(data, dlc, &hb) != MOTION_CAN_OK)
    {
        return false;
    }

    if (!st->can_session_active)
    {
        st->can_session_active = true;
        st->hb_synced = true;
        st->hb_reanchor_pending = false;
        st->last_hb_seq = hb.seq;
        st->t_sess_ms = now_ms;
        return true;
    }

    diff = (uint8_t)(hb.seq - st->last_hb_seq);
    if ((diff >= 1U) && (diff <= 127U))
    {
        st->last_hb_seq = hb.seq;
        st->hb_synced = true;
        st->hb_reanchor_pending = false;
        st->t_sess_ms = now_ms;
        return true;
    }

    /* 非单调心跳：活动态拒绝；安全态触发双帧重锚，窗内严格 +1 才恢复同步并刷狗 */
    in_safe_state = (st->sm.state == MOTION_CAN_STATE_IDLE) ||
                    (st->sm.state == MOTION_CAN_STATE_FAULT_LATCHED);
    if (!in_safe_state)
    {
        return false;
    }

    if (st->hb_reanchor_pending &&
        (hb.seq == (uint8_t)(st->hb_reanchor_seq + 1U)))
    {
        uint32_t dt = (uint32_t)(now_ms - st->hb_reanchor_ms);
        if ((dt >= STEPPER_HB_REANCHOR_MIN_MS) && (dt <= STEPPER_HB_REANCHOR_MAX_MS))
        {
            st->last_hb_seq = hb.seq;
            st->hb_synced = true;
            st->hb_reanchor_pending = false;
            st->t_sess_ms = now_ms;
            return true;
        }
    }

    st->hb_synced = false;
    st->hb_reanchor_pending = true;
    st->hb_reanchor_seq = hb.seq;
    st->hb_reanchor_ms = now_ms;
    return false;
}

static bool slave_handle_ctrl(SlaveStepper_t *st, BspSafetyGuard_t *guard,
                              CanF4Core_t *can_core, const uint8_t *data,
                              uint8_t dlc, uint32_t rx_order_seq, uint32_t now_ms)
{
    MotionCan_CtrlFrame_t ctrl;
    bool hw_clear;

    if ((data == NULL) || (dlc != MOTION_CAN_DLC_CTRL) ||
        (data[6] != 0U) || (data[7] != 0U))
    {
        return false;
    }
    if (MotionCan_DecodeCtrl(data, dlc, &ctrl) != MOTION_CAN_OK)
    {
        return false;
    }

    /* 合法 0x302 刷新会话看门狗（若尚未建联，待心跳或控制帧激活） */
    if (st->can_session_active)
    {
        st->t_sess_ms = now_ms;
    }

    hw_clear = (st->sm.state == MOTION_CAN_STATE_IDLE) &&
               ((can_core == NULL) || (!CanF4Core_IsOffline(can_core))) &&
               (!(st->hard_limit_fb_enabled && st->pb13_low)) &&
               (st->fault_bitmap == 0U);

    switch (ctrl.ctrl_cmd)
    {
        case MOTION_CAN_CTRL_SET_MODE:
            if ((st->sm.state != MOTION_CAN_STATE_IDLE) || (ctrl.sub_mode > 1U))
            {
                return false;
            }
            return (MotionCan_SmOnCtrlCmd(&st->sm, MOTION_CAN_CTRL_SET_MODE,
                                          ctrl.sub_mode) == MOTION_CAN_OK);

        case MOTION_CAN_CTRL_HOMING:
            if ((st->sm.state != MOTION_CAN_STATE_IDLE) ||
                st->post_disable_recheck_pending ||
                (!st->hb_synced) || st->hb_reanchor_pending ||
                (!hw_clear) || (guard == NULL))
            {
                return false;
            }
            if (!BspSafety_TryReleaseInhibit(guard, guard->safety_gen, hw_clear))
            {
                return false;
            }
            if (MotionCan_SmOnCtrlCmd(&st->sm, MOTION_CAN_CTRL_HOMING, 0U) != MOTION_CAN_OK)
            {
                return false;
            }
            st->homed = false;
            st->pb2_en = true;
            /* 实际重新带电 PB2: 0 -> 1 瞬间才释放首次断电基准锁 */
            st->disable_baseline_locked = false;
            return true;

        case MOTION_CAN_CTRL_ENABLE:
            if ((st->sm.state != MOTION_CAN_STATE_IDLE) ||
                (!st->homed) || st->post_disable_recheck_pending ||
                (!st->hb_synced) || st->hb_reanchor_pending ||
                (!hw_clear) || (guard == NULL))
            {
                return false;
            }
            if (st->disable_baseline_locked &&
                (slave_abs_i32(st->actual_step - st->disable_actual_step) > STEPPER_COAST_MAX_STEPS))
            {
                st->homed = false;
                return false;
            }
            if (!BspSafety_TryReleaseInhibit(guard, guard->safety_gen, hw_clear))
            {
                return false;
            }
            if (MotionCan_SmOnCtrlCmd(&st->sm, MOTION_CAN_CTRL_ENABLE, 0U) != MOTION_CAN_OK)
            {
                return false;
            }
            st->pb2_en = true;
            st->disable_baseline_locked = false;
            st->rpdo_allowed_order = rx_order_seq + 1U;
            st->rpdo_seq_init = false;
            st->cmd_step = st->actual_step;
            st->target_step = st->actual_step;
            st->cur_freq_hz = 0U;
            st->t_rpdo_ms = now_ms;
            return true;

        case MOTION_CAN_CTRL_DISABLE:
            if (st->sm.state == MOTION_CAN_STATE_FAULT_LATCHED)
            {
                return false;
            }
            if (st->sm.state == MOTION_CAN_STATE_IDLE)
            {
                return true;
            }
            {
                bool was_homing = (st->sm.state == MOTION_CAN_STATE_HOMING);
                (void)MotionCan_SmOnCtrlCmd(&st->sm, MOTION_CAN_CTRL_DISABLE, 0U);
                slave_enter_power_off(st, now_ms, was_homing);
                return true;
            }

        case MOTION_CAN_CTRL_QUICK_STOP:
            if ((st->sm.state != MOTION_CAN_STATE_OP_ENABLED) &&
                (st->sm.state != MOTION_CAN_STATE_HOMING))
            {
                return false;
            }
            if (MotionCan_SmOnCtrlCmd(&st->sm, MOTION_CAN_CTRL_QUICK_STOP, 0U) != MOTION_CAN_OK)
            {
                return false;
            }
            st->qstop_start_ms = now_ms;
            st->qstop_zero_active = (st->cur_freq_hz == 0U);
            st->qstop_zero_since_ms = now_ms;
            return true;

        case MOTION_CAN_CTRL_FAULT_RESET:
            if (!slave_can_reset_all_faults(st, guard, can_core, now_ms))
            {
                return false;
            }
            if ((st->fault_bitmap & (SLAVE_FAULT_BIT_HARD_LIMIT |
                                     SLAVE_FAULT_BIT_STEP_LOSS_FATAL |
                                     SLAVE_FAULT_BIT_HOMING_TIMEOUT |
                                     SLAVE_FAULT_BIT_QSTOP_TIMEOUT |
                                     SLAVE_FAULT_BIT_TIM5 |
                                     SLAVE_FAULT_BIT_ENCODER)) != 0U)
            {
                st->homed = false;
            }
            if ((slave_abs_i32(st->actual_step - st->disable_actual_step) > STEPPER_COAST_MAX_STEPS) ||
                (slave_abs_i32(st->cmd_step - st->actual_step) > STEPPER_COAST_MAX_STEPS))
            {
                st->homed = false;
            }
            st->fault_bitmap = 0U;
            BspSafety_ClearPendingFlags(guard, true, true, true);
            if (CanF4Core_IsBusOffRecovered(can_core))
            {
                (void)CanF4Core_AckRecovered(can_core);
            }
            st->cmd_step = st->actual_step;
            st->post_disable_recheck_pending = false;
            /* PB2 仍保持 0，disable_baseline_locked 必须维持 true 不变 */
            MotionCan_SmSetFaultConditionPresent(&st->sm, false);
            return (MotionCan_SmOnCtrlCmd(&st->sm, MOTION_CAN_CTRL_FAULT_RESET, 0U) == MOTION_CAN_OK);

        default:
            return false;
    }
}

static bool slave_handle_rpdo(SlaveStepper_t *st, const uint8_t *data, uint8_t dlc,
                              uint32_t rx_order_seq, uint32_t now_ms)
{
    MotionCan_StepperCmdFrame_t cmd;

    if (!MotionCan_SmAllowsRpdoControl(&st->sm))
    {
        return false;
    }
    if (rx_order_seq < st->rpdo_allowed_order)
    {
        return false;
    }
    if ((data == NULL) || (dlc != MOTION_CAN_DLC_PDO) ||
        (data[6] != 0U) || (data[7] != 0U))
    {
        return false;
    }
    if (MotionCan_DecodeStepperCmd(data, dlc, &cmd) != MOTION_CAN_OK)
    {
        return false;
    }
    if (cmd.target_pos_001mm > STEPPER_STROKE_MAX_001MM)
    {
        return false;
    }

    if (st->rpdo_seq_init)
    {
        uint8_t diff = (uint8_t)((cmd.seq - st->last_rpdo_seq) & 0x0FU);
        if ((diff < 1U) || (diff > 7U))
        {
            return false;
        }
    }
    st->rpdo_seq_init = true;
    st->last_rpdo_seq = cmd.seq;

    st->t_rpdo_ms = now_ms;
    if (st->can_session_active)
    {
        st->t_sess_ms = now_ms;
    }

    if ((cmd.flags & MOTION_CAN_STEPPER_FLAG_QUICK_STOP) != 0U)
    {
        (void)MotionCan_SmOnCtrlCmd(&st->sm, MOTION_CAN_CTRL_QUICK_STOP, 0U);
        st->qstop_start_ms = now_ms;
        st->qstop_zero_active = (st->cur_freq_hz == 0U);
        st->qstop_zero_since_ms = now_ms;
        return true;
    }

    if (cmd.mode == MOTION_CAN_STEPPER_MODE_HOLD)
    {
        st->cur_freq_hz = 0U;
        return true;
    }
    if (cmd.mode == MOTION_CAN_STEPPER_MODE_ABS)
    {
        st->target_step = (int32_t)cmd.target_pos_001mm * (int32_t)STEPPER_STEPS_PER_001MM;
        st->max_freq_hz = cmd.max_freq_hz;
        return true;
    }

    /* mode == HOME 在 0x202 中忽略，ENABLE_REQ 不越权 */
    return true;
}

void StepperStandstill_Reset(StepperStandstillWin_t *win)
{
    if (win == NULL)
    {
        return;
    }
    memset(win, 0, sizeof(*win));
}

void StepperStandstill_Push1ms(StepperStandstillWin_t *win, uint16_t raw16, uint32_t now_ms)
{
    if (win == NULL)
    {
        return;
    }

    if (!win->has_sample)
    {
        win->has_sample = true;
        win->last_raw16 = raw16;
        win->cur_unwrapped = 0;
        win->last_sample_ms = now_ms;
        win->ring[0] = 0;
        win->head = 1U;
        win->valid_samples = 1U;
        return;
    }

    {
        uint32_t dt = (uint32_t)(now_ms - win->last_sample_ms);
        if (dt == 0U)
        {
            return;
        }
        if (dt > 1U)
        {
            /* 任意 dt_ms > 1 丢样必须清零重计新鲜 21 样窗口 */
            win->last_raw16 = raw16;
            win->cur_unwrapped = 0;
            win->last_sample_ms = now_ms;
            win->ring[0] = 0;
            win->head = 1U;
            win->valid_samples = 1U;
            return;
        }
    }

    {
        int16_t delta = (int16_t)(raw16 - win->last_raw16);
        win->last_raw16 = raw16;
        win->cur_unwrapped += (int32_t)delta;
        win->last_sample_ms = now_ms;
        win->ring[win->head] = win->cur_unwrapped;
        win->head = (uint8_t)((win->head + 1U) % STEPPER_STANDSTILL_SAMPLES);
        if (win->valid_samples < STEPPER_STANDSTILL_SAMPLES)
        {
            win->valid_samples++;
        }
    }
}

bool StepperStandstill_IsQuiet(const StepperStandstillWin_t *win)
{
    int32_t ordered[STEPPER_STANDSTILL_SAMPLES];
    uint8_t i;
    uint8_t start;

    if ((win == NULL) || (win->valid_samples < STEPPER_STANDSTILL_SAMPLES))
    {
        return false;
    }

    start = win->head;
    for (i = 0U; i < STEPPER_STANDSTILL_SAMPLES; ++i)
    {
        ordered[i] = win->ring[(uint8_t)((start + i) % STEPPER_STANDSTILL_SAMPLES)];
    }
    return slave_check_window21_quiet(ordered);
}

void StepperDiag_Init(StepperDiagFreezeBuf_t *buf)
{
    if (buf == NULL)
    {
        return;
    }
    memset(buf, 0, sizeof(*buf));
    buf->state = STEPPER_DIAG_ARMED;
}

void StepperDiag_Push1ms(StepperDiagFreezeBuf_t *buf, uint16_t raw16,
                         uint32_t now_ms, uint32_t sample_us)
{
    if ((buf == NULL) || (buf->state == STEPPER_DIAG_FROZEN))
    {
        return;
    }

    if (!buf->has_sample)
    {
        buf->has_sample = true;
        buf->last_raw16 = raw16;
        buf->cur_unwrapped = 0;
        buf->last_sample_ms = now_ms;
    }
    else
    {
        uint32_t dt = (uint32_t)(now_ms - buf->last_sample_ms);
        int16_t delta = (int16_t)(raw16 - buf->last_raw16);
        if ((buf->state == STEPPER_DIAG_CAPTURING) && (dt > 1U))
        {
            buf->sample_drop_cnt += (dt - 1U);
        }
        buf->last_raw16 = raw16;
        buf->cur_unwrapped += (int32_t)delta;
        buf->last_sample_ms = now_ms;
    }

    if (buf->state == STEPPER_DIAG_ARMED)
    {
        buf->pre_ring[buf->pre_head] = buf->cur_unwrapped;
        buf->pre_head = (uint8_t)((buf->pre_head + 1U) % STEPPER_DIAG_PRE_SAMPLES);
        if (buf->pre_count < STEPPER_DIAG_PRE_SAMPLES)
        {
            buf->pre_count++;
        }
        return;
    }

    /* CAPTURING：记录 k = 0..448 共 449 个后触发样本，满即冻结 */
    if (!buf->phi_latched)
    {
        buf->phi_us = (uint32_t)(sample_us - buf->trig_us);
        buf->phi_latched = true;
    }

    if (buf->post_count < STEPPER_DIAG_POST_SAMPLES)
    {
        buf->samples[STEPPER_DIAG_PRE_SAMPLES + buf->post_count] = buf->cur_unwrapped;
        buf->post_count++;
        if (buf->post_count == STEPPER_DIAG_POST_SAMPLES)
        {
            buf->state = STEPPER_DIAG_FROZEN;
        }
    }
    else
    {
        buf->buf_overflow = true;
        buf->state = STEPPER_DIAG_FROZEN;
    }
}

bool StepperDiag_Trigger(StepperDiagFreezeBuf_t *buf, uint32_t trig_us)
{
    uint8_t i;

    if ((buf == NULL) || (buf->state != STEPPER_DIAG_ARMED))
    {
        return false;
    }

    /* 将 63 样预触发环按时间升序拷入 samples[0..62] */
    memset(buf->samples, 0, sizeof(buf->samples));
    if (buf->pre_count > 0U)
    {
        uint8_t start = (buf->pre_count < STEPPER_DIAG_PRE_SAMPLES) ? 0U : buf->pre_head;
        uint8_t dst_offset = (uint8_t)(STEPPER_DIAG_PRE_SAMPLES - buf->pre_count);
        for (i = 0U; i < buf->pre_count; ++i)
        {
            uint8_t idx = (uint8_t)((start + i) % STEPPER_DIAG_PRE_SAMPLES);
            buf->samples[dst_offset + i] = buf->pre_ring[idx];
        }
    }

    buf->trig_us = trig_us;
    buf->phi_us = 0U;
    buf->phi_latched = false;
    buf->post_count = 0U;
    buf->sample_drop_cnt = 0U;
    buf->buf_overflow = false;
    buf->state = STEPPER_DIAG_CAPTURING;
    return true;
}

void StepperDiag_EvalSettle(const StepperDiagFreezeBuf_t *buf, StepperSettleSample_t *out)
{
    uint16_t k;

    if (out == NULL)
    {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->status = STEPPER_SETTLE_INVALID;

    if ((buf == NULL) || (buf->state != STEPPER_DIAG_FROZEN) ||
        (buf->sample_drop_cnt > 0U) || buf->buf_overflow ||
        (!buf->phi_latched) || (buf->post_count != STEPPER_DIAG_POST_SAMPLES))
    {
        return;
    }

    for (k = (uint16_t)(STEPPER_STANDSTILL_SAMPLES - 1U); k < STEPPER_DIAG_POST_SAMPLES; ++k)
    {
        uint16_t end_idx = (uint16_t)(STEPPER_DIAG_PRE_SAMPLES + k);
        uint16_t start_idx = (uint16_t)(end_idx - (STEPPER_STANDSTILL_SAMPLES - 1U));
        if (slave_check_window21_quiet(&buf->samples[start_idx]))
        {
            uint32_t t_settle_us = buf->phi_us + ((uint32_t)k * 1000U);
            if (t_settle_us <= STEPPER_DIAG_T_OBS_US)
            {
                out->status = STEPPER_SETTLE_OBSERVED;
                out->t_settle_us = t_settle_us;
                out->t_quiet_start_us = (t_settle_us >= 20000U) ? (t_settle_us - 20000U) : 0U;
                return;
            }
            /* 超过 448.0 ms（如 448.8 ms）严格归入右删失，不与 <= 448.0 ms 混排 */
            out->status = STEPPER_SETTLE_RIGHT_CENSORED;
            out->t_settle_us = STEPPER_DIAG_T_OBS_US;
            out->late_window_us = t_settle_us;
            return;
        }
    }

    out->status = STEPPER_SETTLE_RIGHT_CENSORED;
    out->t_settle_us = STEPPER_DIAG_T_OBS_US;
}

void StepperDiag_ComputeQuantile(const StepperSettleSample_t *samples, size_t count,
                                 uint16_t q_permille, uint32_t *scratch_obs,
                                 size_t scratch_cap, StepperQuantileResult_t *out)
{
    size_t i;

    if (out == NULL)
    {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->status = STEPPER_QUANTILE_NO_VALID;

    if ((samples == NULL) || (count == 0U) || (q_permille == 0U) || (q_permille > 1000U))
    {
        return;
    }

    for (i = 0U; i < count; ++i)
    {
        if (samples[i].status == STEPPER_SETTLE_INVALID)
        {
            out->n_invalid++;
        }
        else if (samples[i].status == STEPPER_SETTLE_OBSERVED)
        {
            if ((scratch_obs != NULL) && (out->n_obs < scratch_cap))
            {
                scratch_obs[out->n_obs] = samples[i].t_settle_us;
            }
            out->n_obs++;
        }
        else
        {
            out->n_cens++;
        }
    }

    out->n_valid = out->n_obs + out->n_cens;
    if (out->n_valid == 0U)
    {
        out->status = STEPPER_QUANTILE_NO_VALID;
        return;
    }

    /* 1-based 精确上取整秩 r_q = ceil(q * N_valid) */
    out->rank_q = (uint32_t)((((uint64_t)out->n_valid * (uint64_t)q_permille) + 999U) / 1000U);
    if (out->rank_q == 0U)
    {
        out->rank_q = 1U;
    }

    if (out->rank_q > out->n_obs)
    {
        out->status = STEPPER_QUANTILE_CENSORED_GT_TOBS;
        out->value_us = STEPPER_DIAG_T_OBS_US;
        return;
    }

    if ((scratch_obs == NULL) || (out->n_obs > scratch_cap))
    {
        out->status = STEPPER_QUANTILE_NO_VALID;
        return;
    }

    slave_sort_u32(scratch_obs, (size_t)out->n_obs);
    out->status = STEPPER_QUANTILE_EXACT;
    out->value_us = scratch_obs[out->rank_q - 1U];
}

void SlaveStepper_Init(SlaveStepper_t *st, bool hard_limit_fb_enabled)
{
    if (st == NULL)
    {
        return;
    }
    memset(st, 0, sizeof(*st));
    MotionCan_SmInit(&st->sm);
    (void)MotionCan_SmOnInitComplete(&st->sm);
    StepperStandstill_Reset(&st->standstill);
    st->hard_limit_fb_enabled = hard_limit_fb_enabled;
    st->pb2_en = false;
    st->disable_baseline_locked = true;
    st->disable_actual_step = 0;
    st->post_disable_recheck_pending = true;
    st->max_freq_hz = STEPPER_FREQ_MIN_HZ;
}

void SlaveStepper_On1msSample(SlaveStepper_t *st, BspSafetyGuard_t *guard,
                              CanF4Core_t *can_core, uint16_t raw16,
                              int32_t actual_step, bool pb13_low, uint32_t now_ms)
{
    if (st == NULL)
    {
        return;
    }

    st->actual_step = actual_step;
    st->pb13_low = pb13_low;
    if (pb13_low)
    {
        st->pb13_high_ms = 0U;
    }
    else if (st->pb13_high_ms < 60000U)
    {
        st->pb13_high_ms++;
    }

    /* 配置 B 上电或运行态电平轮询：PB13 为低无需新边沿即锁 HARD_LIMIT 0x08 */
    if (st->hard_limit_fb_enabled && pb13_low &&
        ((st->fault_bitmap & SLAVE_FAULT_BIT_HARD_LIMIT) == 0U))
    {
        slave_latch_fault_internal(st, guard, can_core, SLAVE_FAULT_BIT_HARD_LIMIT,
                                   MOTION_CAN_FAULT_HARD_LIMIT, 0U, true, now_ms);
    }

    /* 轨 1 实时停稳窗口永不冻结 */
    StepperStandstill_Push1ms(&st->standstill, raw16, now_ms);

    /* 整个 PB2==0 期间持续按首次断电基准校验滑行量 */
    slave_check_coast_in_power_off(st);

    /* 断电后新鲜 21 样停稳结案（不解除 disable_baseline_locked） */
    slave_finalize_post_disable_if_quiet(st);

    /* QUICK_STOP 零发步满 51 ms 且满足 21 样停稳 -> 落回 IDLE 并保留原 t_sess_ms */
    if (st->sm.state == MOTION_CAN_STATE_QUICK_STOP)
    {
        if (st->qstop_zero_active &&
            ((uint32_t)(now_ms - st->qstop_zero_since_ms) >= STEPPER_QSTOP_ZERO_HOLD_MS) &&
            StepperStandstill_IsQuiet(&st->standstill))
        {
            (void)MotionCan_SmOnQuickStopDone(&st->sm);
            slave_enter_power_off(st, now_ms, false);
        }
        else if ((uint32_t)(now_ms - st->qstop_start_ms) >= STEPPER_QSTOP_TIMEOUT_MS)
        {
            slave_latch_fault_internal(st, guard, can_core, SLAVE_FAULT_BIT_QSTOP_TIMEOUT,
                                       MOTION_CAN_FAULT_INTERNAL, STEPPER_AUX_QSTOP_TIMEOUT,
                                       true, now_ms);
        }
    }
}

void SlaveStepper_CheckWatchdogs(SlaveStepper_t *st, BspSafetyGuard_t *guard,
                                 CanF4Core_t *can_core, uint32_t now_ms)
{
    if (st == NULL)
    {
        return;
    }

    /* 重锚超过 250 ms：清 pending，但保持 hb_synced=false 持续禁入 HOMING/ENABLE */
    if (st->hb_reanchor_pending &&
        ((uint32_t)(now_ms - st->hb_reanchor_ms) > STEPPER_HB_REANCHOR_MAX_MS))
    {
        st->hb_reanchor_pending = false;
        st->hb_synced = false;
    }

    /* 301 ms 会话狗：已联机且非 FAULT_LATCHED 时无条件先判超时并抢占一切状态 */
    if (st->can_session_active &&
        (st->sm.state != MOTION_CAN_STATE_FAULT_LATCHED) &&
        (st->sm.state != MOTION_CAN_STATE_INIT) &&
        ((uint32_t)(now_ms - st->t_sess_ms) >= STEPPER_WDG_SESSION_MS))
    {
        slave_latch_fault_internal(st, guard, can_core, SLAVE_FAULT_BIT_CAN_WDG,
                                   MOTION_CAN_FAULT_CAN_WDG_TIMEOUT, 0U, false, now_ms);
        return;
    }

    /* 51 ms 运动狗：仅 OP_ENABLED 计时，超时进 QUICK_STOP */
    if ((st->sm.state == MOTION_CAN_STATE_OP_ENABLED) &&
        ((uint32_t)(now_ms - st->t_rpdo_ms) >= STEPPER_WDG_MOTION_MS))
    {
        (void)MotionCan_SmOnCtrlCmd(&st->sm, MOTION_CAN_CTRL_QUICK_STOP, 0U);
        st->qstop_start_ms = now_ms;
        st->qstop_zero_active = (st->cur_freq_hz == 0U);
        st->qstop_zero_since_ms = now_ms;
    }
}

void SlaveStepper_On10msControlTick(SlaveStepper_t *st, BspSafetyGuard_t *guard,
                                    CanF4Core_t *can_core, uint32_t now_ms)
{
    if (st == NULL)
    {
        return;
    }

    if (st->sm.state == MOTION_CAN_STATE_QUICK_STOP)
    {
        if (st->homed && (st->cur_freq_hz > STEPPER_FREQ_MIN_HZ))
        {
            int32_t d_actual = (st->cur_dir == STEPPER_DIR_FWD)
                                   ? (STEPPER_STROKE_MAX_STEPS - st->actual_step)
                                   : st->actual_step;
            int32_t d_cmd = (st->cur_dir == STEPPER_DIR_FWD)
                                ? (STEPPER_STROKE_MAX_STEPS - st->cmd_step)
                                : st->cmd_step;
            int32_t d_worst;

            if (d_actual < 0)
            {
                d_actual = 0;
            }
            if (d_cmd < 0)
            {
                d_cmd = 0;
            }
            d_worst = (d_actual < d_cmd) ? d_actual : d_cmd;
            if (d_worst <= StepperMotion_ComputeDqstop(st->cur_freq_hz))
            {
                slave_latch_fault_internal(st, guard, can_core, SLAVE_FAULT_BIT_HARD_LIMIT,
                                           MOTION_CAN_FAULT_HARD_LIMIT, 0U, true, now_ms);
                return;
            }
        }

        if (st->cur_freq_hz > STEPPER_FREQ_MIN_HZ)
        {
            if (st->cur_freq_hz > (STEPPER_FREQ_MIN_HZ + STEPPER_QSTOP_DECEL_HZ_10MS))
            {
                st->cur_freq_hz = (uint16_t)(st->cur_freq_hz - STEPPER_QSTOP_DECEL_HZ_10MS);
            }
            else
            {
                st->cur_freq_hz = STEPPER_FREQ_MIN_HZ;
            }
        }
        else if (st->cur_freq_hz > 0U)
        {
            st->cur_freq_hz = 0U;
            st->qstop_zero_active = true;
            st->qstop_zero_since_ms = now_ms;
        }
    }
}

bool SlaveStepper_OnEstopFrame(SlaveStepper_t *st, BspSafetyGuard_t *guard,
                               CanF4Core_t *can_core, const uint8_t *data,
                               uint8_t dlc, uint32_t rx_order_seq, uint32_t now_ms)
{
    MotionCan_EstopFrame_t estop;

    if ((st == NULL) || (MotionCan_DecodeEstop(data, dlc, &estop) != MOTION_CAN_OK))
    {
        return false;
    }

    if ((rx_order_seq + 1U) > st->min_allowed_order)
    {
        st->min_allowed_order = rx_order_seq + 1U;
    }

    if (estop.cmd == MOTION_CAN_ESTOP_LATCH)
    {
        if (guard != NULL)
        {
            BspSafety_OnEvent(guard, NULL, NULL, BSP_SAFETY_EVT_ESTOP_LATCH, estop.src_node);
        }
        st->fault_bitmap |= SLAVE_FAULT_BIT_ESTOP;
        MotionCan_SmSetFaultConditionPresent(&st->sm, true);
        (void)MotionCan_SmOnEstop(&st->sm, MOTION_CAN_ESTOP_LATCH);
        slave_enter_power_off(st, now_ms, false);
        if (can_core != NULL)
        {
            (void)CanF4Core_QueueEmcy(can_core, (uint8_t)MOTION_CAN_FAULT_ESTOP_BROADCAST,
                                      (uint8_t)MOTION_CAN_SEV_FATAL_LATCH, estop.src_node);
        }
        return true;
    }

    /* SAFE_DISABLE (2)：清 estop_level_active，绝不解锁 FAULT_LATCHED，也绝不覆盖首次断电基准 */
    if (guard != NULL)
    {
        BspSafety_OnEvent(guard, NULL, NULL, BSP_SAFETY_EVT_SAFE_DISABLE, estop.src_node);
    }
    if ((st->sm.state == MOTION_CAN_STATE_HOMING) ||
        (st->sm.state == MOTION_CAN_STATE_OP_ENABLED) ||
        (st->sm.state == MOTION_CAN_STATE_QUICK_STOP))
    {
        bool was_homing = (st->sm.state == MOTION_CAN_STATE_HOMING);
        (void)MotionCan_SmOnEstop(&st->sm, MOTION_CAN_ESTOP_SAFE_DISABLE);
        slave_enter_power_off(st, now_ms, was_homing);
    }
    else
    {
        /* 已在 IDLE / FAULT_LATCHED：绝不解锁、绝不覆盖基准，但重置新鲜停稳计数 */
        slave_enter_power_off(st, now_ms, false);
    }
    return true;
}

bool SlaveStepper_OnCanRx(SlaveStepper_t *st, BspSafetyGuard_t *guard,
                          CanF4Core_t *can_core, uint16_t can_id,
                          const uint8_t *data, uint8_t dlc,
                          uint32_t rx_order_seq, uint32_t now_ms)
{
    if (st == NULL)
    {
        return false;
    }
    if (can_id == MOTION_CAN_ID_ESTOP)
    {
        return SlaveStepper_OnEstopFrame(st, guard, can_core, data, dlc, rx_order_seq, now_ms);
    }
    if (rx_order_seq < st->min_allowed_order)
    {
        return false;
    }

    if (can_id == MOTION_CAN_ID_HEARTBEAT)
    {
        return slave_handle_heartbeat(st, can_core, data, dlc, now_ms);
    }
    if (can_id == MOTION_CAN_ID_CTRL_STEPPER)
    {
        return slave_handle_ctrl(st, guard, can_core, data, dlc, rx_order_seq, now_ms);
    }
    if (can_id == MOTION_CAN_ID_RPDO1_STEPPER)
    {
        return slave_handle_rpdo(st, data, dlc, rx_order_seq, now_ms);
    }
    return false;
}

void SlaveStepper_OnFault(SlaveStepper_t *st, BspSafetyGuard_t *guard,
                          CanF4Core_t *can_core, uint32_t fault_bit,
                          MotionCan_FaultCode_t fault_code, uint16_t aux_value,
                          bool clear_homed, uint32_t now_ms)
{
    if (st == NULL)
    {
        return;
    }
    slave_latch_fault_internal(st, guard, can_core, fault_bit, fault_code,
                               aux_value, clear_homed, now_ms);
}

bool SlaveStepper_TryCommitHomingDone(SlaveStepper_t *st, const BspSafetyGuard_t *guard,
                                      uint32_t entry_safety_gen, uint32_t now_ms)
{
    if ((st == NULL) || (guard == NULL))
    {
        return false;
    }

    /* 最终 < 2 us 临界区原子复核：若静置期被任意安全 ISR 抢占，严禁置零且保持 homed=false */
    if ((guard->safety_gen != entry_safety_gen) ||
        guard->safety_inhibit ||
        guard->estop_latch_pending ||
        BspSafety_HasAnyTim5Fault(guard) ||
        (st->sm.state != MOTION_CAN_STATE_HOMING))
    {
        st->homed = false;
        return false;
    }

    st->cmd_step = 0;
    st->actual_step = 0;
    st->target_step = 0;
    st->homed = true;
    (void)MotionCan_SmOnHomingDone(&st->sm);
    slave_enter_power_off(st, now_ms, false);
    return true;
}

void SlaveStepper_AdvanceOrderGate(SlaveStepper_t *st, uint32_t min_allowed_order)
{
    if (st == NULL)
    {
        return;
    }
    if (min_allowed_order > st->min_allowed_order)
    {
        st->min_allowed_order = min_allowed_order;
    }
}
