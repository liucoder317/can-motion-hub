#include "stepper_motion.h"

#include <stddef.h>

static uint32_t isqrt_u64(uint64_t x)
{
    uint64_t op = x;
    uint64_t res = 0ULL;
    uint64_t one = 1ULL << 62U;

    while (one > op)
    {
        one >>= 2U;
    }
    while (one != 0ULL)
    {
        if (op >= (res + one))
        {
            op -= res + one;
            res = (res >> 1U) + one;
        }
        else
        {
            res >>= 1U;
        }
        one >>= 2U;
    }
    return (uint32_t)res;
}

static uint16_t ceil_div100_u16(uint16_t freq_hz)
{
    return (uint16_t)(((uint32_t)freq_hz + 99U) / 100U);
}

static int32_t abs_i32(int32_t v)
{
    return (v < 0) ? -v : v;
}

static int16_t sat_i16(int32_t v)
{
    if (v > 32767)
    {
        return 32767;
    }
    if (v < -32768)
    {
        return -32768;
    }
    return (int16_t)v;
}

static uint16_t calc_hi_lease(uint16_t next_freq_hz, int32_t d_bound_worst)
{
    const uint16_t nominal = ceil_div100_u16(next_freq_hz);
    const int32_t headroom = d_bound_worst - 22;
    if (headroom <= 1)
    {
        return 1U;
    }
    if ((int32_t)nominal < headroom)
    {
        return nominal;
    }
    return (uint16_t)headroom;
}

int32_t StepperMotion_ComputeShi(uint16_t freq_hz)
{
    if (freq_hz <= STEPPER_FREQ_MIN_HZ)
    {
        return 0;
    }

    int32_t steps = 1;
    uint16_t v = freq_hz;
    while (v > (uint16_t)(STEPPER_FREQ_MIN_HZ + STEPPER_QSTOP_DECEL_HZ_10MS))
    {
        v = (uint16_t)(v - STEPPER_QSTOP_DECEL_HZ_10MS);
        steps += (int32_t)ceil_div100_u16(v) + 1;
    }
    return steps;
}

int32_t StepperMotion_ComputeDqstop(uint16_t freq_hz)
{
    if (freq_hz <= STEPPER_FREQ_MIN_HZ)
    {
        return 0;
    }
    return 21 + StepperMotion_ComputeShi(freq_hz);
}

uint16_t StepperMotion_ComputeVbrakeTgt(int32_t d_steps, uint16_t cur_freq_hz)
{
    if (d_steps <= 0)
    {
        return 0U;
    }
    const int32_t d_tick = (int32_t)(cur_freq_hz / 100U);
    if (d_steps <= d_tick)
    {
        return STEPPER_FREQ_MIN_HZ;
    }
    const uint64_t arg = 250000ULL + (8000ULL * (uint64_t)(d_steps - d_tick));
    const uint32_t root = isqrt_u64(arg);
    if (root > STEPPER_FREQ_MAX_HZ)
    {
        return STEPPER_FREQ_MAX_HZ;
    }
    return (uint16_t)root;
}

uint16_t StepperMotion_ComputeVbrakeBnd(int32_t d_steps, uint16_t cur_freq_hz)
{
    if (d_steps <= 0)
    {
        return 0U;
    }
    const int32_t d_tick = (int32_t)(cur_freq_hz / 100U);
    if (d_steps <= (40 + d_tick))
    {
        return STEPPER_FREQ_MIN_HZ;
    }
    const uint64_t arg = 250000ULL + (8000ULL * (uint64_t)(d_steps - 40 - d_tick));
    const uint32_t root = isqrt_u64(arg);
    if (root > STEPPER_FREQ_MAX_HZ)
    {
        return STEPPER_FREQ_MAX_HZ;
    }
    return (uint16_t)root;
}

bool StepperMotion_HighSpeedAdmit(int32_t d_bound_worst, uint16_t next_freq_hz)
{
    if (next_freq_hz <= STEPPER_FREQ_MIN_HZ)
    {
        return true;
    }
    const int32_t gate1_margin = 40 + (int32_t)(next_freq_hz / 100U);
    const int32_t one_tick_plus_inflight = (int32_t)ceil_div100_u16(next_freq_hz) + 1;
    const int32_t d_qstop = StepperMotion_ComputeDqstop(next_freq_hz);

    return (d_bound_worst > gate1_margin) &&
           ((d_bound_worst - one_tick_plus_inflight) > d_qstop);
}

void StepperMotion_ComputeSpeedDecision(const StepperSpeedQuery_t *q,
                                        StepperSpeedDecision_t *out)
{
    if (out == NULL)
    {
        return;
    }
    out->hard_limit_fault = false;
    out->keep_cur_dir = false;
    out->max_lease_steps = 0U;
    out->next_freq_hz = 0U;
    if (q == NULL)
    {
        return;
    }

    const int32_t d_bound_worst = (q->d_bound_actual < q->d_bound_cmd)
                                      ? q->d_bound_actual
                                      : q->d_bound_cmd;
    const int32_t d_tick = (int32_t)(q->cur_freq_hz / 100U);
    /* 优先级 1：硬保护 HARD_LIMIT (0x08) */
    if (q->homed &&
        (q->cur_freq_hz > STEPPER_FREQ_MIN_HZ) &&
        (d_bound_worst <= StepperMotion_ComputeDqstop(q->cur_freq_hz)))
    {
        out->hard_limit_fault = true;
        return;
    }

    const uint16_t v_bnd = StepperMotion_ComputeVbrakeBnd(d_bound_worst, q->cur_freq_hz);
    const uint16_t v_tgt = StepperMotion_ComputeVbrakeTgt(q->d_target, q->cur_freq_hz);

    /* 优先级 2 & 3：已处于高速时的受控梯形减速（-200Hz/10ms，绝不强钳 500Hz） */
    const bool need_hi_decel = (q->cur_freq_hz > STEPPER_FREQ_MIN_HZ) &&
                               ((d_bound_worst <= (40 + d_tick)) ||
                                (q->cur_freq_hz > v_bnd) ||
                                (q->desired_dir != q->cur_dir) ||
                                (q->cur_freq_hz > v_tgt));
    if (need_hi_decel)
    {
        const uint16_t next = (q->cur_freq_hz > (uint16_t)(STEPPER_FREQ_MIN_HZ + STEPPER_QSTOP_DECEL_HZ_10MS))
                                  ? (uint16_t)(q->cur_freq_hz - STEPPER_QSTOP_DECEL_HZ_10MS)
                                  : STEPPER_FREQ_MIN_HZ;
        out->keep_cur_dir = true;
        out->next_freq_hz = next;
        out->max_lease_steps = (next > STEPPER_FREQ_MIN_HZ)
                                   ? calc_hi_lease(next, d_bound_worst)
                                   : 5U;
        return;
    }

    /* 优先级4：常规跟轨及全部cur_freq <= 500Hz */
    if (q->target_in_deadband)
    {
        return;
    }
    if ((q->cur_freq_hz > 0U) && (q->desired_dir != q->cur_dir))
    {
        out->keep_cur_dir = true;
        return;
    }

    uint16_t v_cand = (q->v_max_hz > STEPPER_FREQ_MAX_HZ) ? STEPPER_FREQ_MAX_HZ : q->v_max_hz;
    if (v_tgt < v_cand)
    {
        v_cand = v_tgt;
    }
    if (v_bnd < v_cand)
    {
        v_cand = v_bnd;
    }

    uint16_t next = STEPPER_FREQ_MIN_HZ;
    if (q->cur_freq_hz > 0U)
    {
        const uint16_t acc_cap = (uint16_t)(q->cur_freq_hz + STEPPER_ACCEL_HZ_PER_10MS);
        next = (v_cand < acc_cap) ? v_cand : acc_cap;
        if (next < STEPPER_FREQ_MIN_HZ)
        {
            next = STEPPER_FREQ_MIN_HZ;
        }
    }
    /*提速/保速准入双门禁(未通过时：低速钳 500Hz，高速转受控-200Hz减速)*/
    if ((next > STEPPER_FREQ_MIN_HZ) && !StepperMotion_HighSpeedAdmit(d_bound_worst, next))
    {
        if (q->cur_freq_hz <= STEPPER_FREQ_MIN_HZ)
        {
            next = STEPPER_FREQ_MIN_HZ;
        }
        else
        {
            next = (q->cur_freq_hz > (uint16_t)(STEPPER_FREQ_MIN_HZ + STEPPER_QSTOP_DECEL_HZ_10MS))
                       ? (uint16_t)(q->cur_freq_hz - STEPPER_QSTOP_DECEL_HZ_10MS)
                       : STEPPER_FREQ_MIN_HZ;
            out->keep_cur_dir = true;
        }
    }

    if (next <= STEPPER_FREQ_MIN_HZ)
    {
        const int32_t d_bound_low = q->closed_loop ? q->d_bound_actual : q->d_bound_cmd;
        if (d_bound_low <= 0)
        {
            return;
        }
        out->next_freq_hz = STEPPER_FREQ_MIN_HZ;
        out->max_lease_steps = 5U;
        return;
    }

    out->next_freq_hz = next;
    out->max_lease_steps = calc_hi_lease(next, d_bound_worst);
}

MotionCan_FaultCode_t StepperMotion_UpdateCompSat(StepperEncMonitor_t *mon,
                                                  bool closed_loop,
                                                  bool target_in_deadband,
                                                  uint8_t desired_dir,
                                                  int32_t cmd_step)
{
    if (mon == NULL)
    {
        return MOTION_CAN_FAULT_NONE;
    }
    const bool at_comp_cap =
        closed_loop && !target_in_deadband &&
        (((desired_dir == STEPPER_DIR_FWD) && (cmd_step >= STEPPER_PHYS_MAX_STEPS)) ||
         ((desired_dir == STEPPER_DIR_REV) && (cmd_step <= STEPPER_PHYS_MIN_STEPS)));

    if (!at_comp_cap)
    {
        mon->comp_sat_ms = 0U;
        return MOTION_CAN_FAULT_NONE;
    }

    mon->comp_sat_ms = (uint16_t)(mon->comp_sat_ms + STEPPER_CTRL_PERIOD_MS);
    if (mon->comp_sat_ms >= STEPPER_COMP_SAT_FAULT_MS)
    {
        return MOTION_CAN_FAULT_STEP_LOSS_FATAL;
    }
    return MOTION_CAN_FAULT_NONE;
}

int32_t StepperMotion_EncCountsToSteps(int64_t total_cnt)
{
    /* 64-bit 对称四舍五入：step = round(sign * total_cnt * 1600 / 4096) */
    const int64_t num = (int64_t)STEPPER_ENC_SIGN * total_cnt * (int64_t)STEPPER_STEPS_PER_REV;
    const int64_t den = (int64_t)STEPPER_ENC_CPR;
    const int64_t rounded = (num >= 0) ? ((num + (den / 2)) / den) : ((num - (den / 2)) / den);
    return (int32_t)rounded;
}

void StepperMotion_EncInit(StepperEncMonitor_t *mon, uint16_t raw16)
{
    if (mon == NULL)
    {
        return;
    }
    mon->initialized = true;
    mon->last_raw16 = raw16;
    mon->enc_total_cnt = 0;
    mon->actual_step = 0;
    mon->step_err = 0;
    mon->step_warn_active = false;
    mon->dir_step_acc = 0;
    mon->dir_enc_step_acc = 0;
    mon->dir_acc_dir = STEPPER_DIR_FWD;
    mon->stall_step_acc = 0;
    mon->stall_enc_cnt_acc = 0;
    mon->stall_acc_dir = STEPPER_DIR_FWD;
    mon->comp_sat_ms = 0U;
}

void StepperMotion_EncResetOrigin(StepperEncMonitor_t *mon)
{
    if (mon == NULL)
    {
        return;
    }
    mon->enc_total_cnt = 0;
    mon->actual_step = 0;
    mon->step_err = 0;
    mon->step_warn_active = false;
    mon->comp_sat_ms = 0U;
    StepperMotion_EncResetMotionTrackers(mon);
}

void StepperMotion_EncResetMotionTrackers(StepperEncMonitor_t *mon)
{
    if (mon == NULL)
    {
        return;
    }
    mon->dir_step_acc = 0;
    mon->dir_enc_step_acc = 0;
    mon->stall_step_acc = 0;
    mon->stall_enc_cnt_acc = 0;
}

MotionCan_FaultCode_t StepperMotion_EncStep10ms(StepperEncMonitor_t *mon,
                                                uint16_t raw16,
                                                int32_t cmd_step,
                                                int32_t cmd_delta_steps,
                                                uint8_t move_dir,
                                                bool pwm_running,
                                                bool op_enabled_homed,
                                                bool is_homing)
{
    if (mon == NULL)
    {
        return MOTION_CAN_FAULT_NONE;
    }
    if (!mon->initialized)
    {
        StepperMotion_EncInit(mon, raw16);
        return MOTION_CAN_FAULT_NONE;
    }

    const int16_t raw_delta = (int16_t)(raw16 - mon->last_raw16);
    mon->last_raw16 = raw16;
    const int32_t prev_actual = mon->actual_step;
    mon->enc_total_cnt += (int64_t)raw_delta;
    mon->actual_step = StepperMotion_EncCountsToSteps(mon->enc_total_cnt);
    const int32_t actual_delta = mon->actual_step - prev_actual;

    /* 1. 停波态单 10 ms 编码器异常跳变 */
    if (!pwm_running)
    {
        StepperMotion_EncResetMotionTrackers(mon);
        if (abs_i32((int32_t)raw_delta) > STEPPER_IDLE_ENC_JUMP_MAX_CNT)
        {
            return MOTION_CAN_FAULT_ENCODER_ERR;
        }
    }
    else
    {
        /* 2. 独立方向反接监测 */
        if (mon->dir_acc_dir != move_dir)
        {
            mon->dir_acc_dir = move_dir;
            mon->dir_step_acc = 0;
            mon->dir_enc_step_acc = 0;
        }
        const int32_t signed_dir_enc =
            (move_dir == STEPPER_DIR_FWD) ? actual_delta : -actual_delta;
        mon->dir_step_acc += abs_i32(cmd_delta_steps);
        mon->dir_enc_step_acc += signed_dir_enc;
        if ((mon->dir_step_acc >= STEPPER_DIR_REV_CMD_STEPS) &&
            (mon->dir_enc_step_acc <= STEPPER_DIR_REV_ENC_STEPS))
        {
            return MOTION_CAN_FAULT_ENCODER_ERR;
        }

        /* 3. 独立堵转/断线监测 */
        if (mon->stall_acc_dir != move_dir)
        {
            mon->stall_acc_dir = move_dir;
            mon->stall_step_acc = 0;
            mon->stall_enc_cnt_acc = 0;
        }
        mon->stall_step_acc += abs_i32(cmd_delta_steps);
        mon->stall_enc_cnt_acc += (int32_t)raw_delta;
        if (abs_i32(mon->stall_enc_cnt_acc) >= STEPPER_STALL_MIN_ENC_CNT)
        {
            mon->stall_step_acc = 0;
            mon->stall_enc_cnt_acc = 0;
        }
        else if (mon->stall_step_acc >= STEPPER_STALL_CMD_STEPS)
        {
            return is_homing ? MOTION_CAN_FAULT_ENCODER_ERR
                             : MOTION_CAN_FAULT_STEP_LOSS_FATAL;
        }
    }

    /* 4. 累计丢步监测（OP_ENABLED && homed，永不清零） */
    if (op_enabled_homed)
    {
        const int32_t err = cmd_step - mon->actual_step;
        mon->step_err = sat_i16(err);
        const int32_t abs_err = abs_i32(err);
        if (abs_err > STEPPER_LOSS_FATAL_STEPS)
        {
            return MOTION_CAN_FAULT_STEP_LOSS_FATAL;
        }
        if (abs_err > STEPPER_LOSS_WARN_SET_STEPS)
        {
            mon->step_warn_active = true;
        }
        else if (abs_err <= STEPPER_LOSS_WARN_CLR_STEPS)
        {
            mon->step_warn_active = false;
        }
    }

    return MOTION_CAN_FAULT_NONE;
}

int32_t StepperMotion_HomingTolSteps(int32_t cmd_steps)
{
    if (cmd_steps <= 0)
    {
        return 8;
    }
    const int32_t tol = ((cmd_steps * 15) / 100) + 8;
    return (tol > STEPPER_HOME_TOL_MAX_STEPS) ? STEPPER_HOME_TOL_MAX_STEPS : tol;
}

void StepperMotion_EvalSeek2Stop(const StepperSeek2StopSnap_t *snap,
                                 StepperSeek2StopResult_t *res)
{
    if ((snap == NULL) || (res == NULL))
    {
        return;
    }
    res->accepted = false;
    res->tim5_fault = false;
    res->branch = 0U;
    res->c_stop_cons = snap->hw_cmd_step;

    const int32_t lateness_cyc = (int32_t)(snap->now_cyc - snap->expected_cc1_cyc);

    /* 情形 A：无条件优先拒判，绝不依附 was_running */
    if (snap->tim5_fault_any)
    {
        res->tim5_fault = true;
        return;
    }
    if (snap->safety_inhibit || (snap->safety_gen != snap->entry_safety_gen))
    {
        return;
    }
    if (snap->was_running)
    {
        if ((snap->cc1if_set && (snap->frozen_cnt < snap->ccr1_us)) ||
            (lateness_cyc >= snap->deadline_cyc))
        {
            res->tim5_fault = true;
            return;
        }
        /* 情形 B：0 脉未入账 */
        if (!snap->cc1if_set && (snap->frozen_cnt >= snap->ccr1_us))
        {
            res->accepted = true;
            res->branch = 1U;
            res->c_stop_cons = snap->hw_cmd_step;
            return;
        }
        /* 情形 C：严格证明至多 1 脉未入账，保守扣 1 脉 */
        res->accepted = true;
        res->branch = 2U;
        res->c_stop_cons = snap->hw_cmd_step - 1;
        return;
    }

    /* !was_running：仅当正常租约耗尽且结清才入情形 B */
    if (snap->normal_lease_done)
    {
        res->accepted = true;
        res->branch = 1U;
        res->c_stop_cons = snap->hw_cmd_step;
    }
}
