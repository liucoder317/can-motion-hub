#include "bsp_safety_f4_core.h"
#include "hub_master.h"
#include "motion_can_proto.h"

#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct
{
    uint32_t state;
} Prng32_t;

static uint32_t prng_next(Prng32_t *rng)
{
    uint32_t x = rng->state;
    x ^= x << 13U;
    x ^= x >> 17U;
    x ^= x << 5U;
    rng->state = x;
    return x;
}

static uint32_t prng_range(Prng32_t *rng, uint32_t bound)
{
    return prng_next(rng) % bound;
}

static void fill_random_bytes(Prng32_t *rng, uint8_t buf[8])
{
    const uint32_t w0 = prng_next(rng);
    const uint32_t w1 = prng_next(rng);
    buf[0] = (uint8_t)(w0 & 0xFFU);
    buf[1] = (uint8_t)((w0 >> 8U) & 0xFFU);
    buf[2] = (uint8_t)((w0 >> 16U) & 0xFFU);
    buf[3] = (uint8_t)((w0 >> 24U) & 0xFFU);
    buf[4] = (uint8_t)(w1 & 0xFFU);
    buf[5] = (uint8_t)((w1 >> 8U) & 0xFFU);
    buf[6] = (uint8_t)((w1 >> 16U) & 0xFFU);
    buf[7] = (uint8_t)((w1 >> 24U) & 0xFFU);
}

static void test_proto_fuzz_and_roundtrip_property(void)
{
    Prng32_t rng = {.state = 0x2468ACE1UL};
    uint32_t accepted_total = 0U;

    for (uint32_t iter = 0U; iter < 40000U; ++iter)
    {
        uint8_t raw[8] = {0};
        uint8_t re_buf[8] = {0};
        uint8_t re_dlc = 0U;
        fill_random_bytes(&rng, raw);

        /* 75% bias toward protocol DLCs (2, 4, 8) and 25% arbitrary 0..15 */
        uint8_t dlc;
        const uint32_t dlc_pick = prng_range(&rng, 4U);
        if (dlc_pick == 0U)
        {
            dlc = MOTION_CAN_DLC_ESTOP;
        }
        else if (dlc_pick == 1U)
        {
            dlc = MOTION_CAN_DLC_EMCY;
        }
        else if (dlc_pick == 2U)
        {
            dlc = MOTION_CAN_DLC_PDO;
        }
        else
        {
            dlc = (uint8_t)prng_range(&rng, 16U);
        }

        const uint32_t kind = prng_range(&rng, 9U);
        if (kind == 0U)
        {
            MotionCan_EstopFrame_t f = {0};
            MotionCan_EstopFrame_t f2 = {0};
            if (MotionCan_DecodeEstop(raw, dlc, &f) == MOTION_CAN_OK)
            {
                assert(dlc == MOTION_CAN_DLC_ESTOP);
                assert(MotionCan_EncodeEstop(&f, re_buf, &re_dlc) == MOTION_CAN_OK);
                assert(re_dlc == dlc);
                assert(MotionCan_DecodeEstop(re_buf, re_dlc, &f2) == MOTION_CAN_OK);
                assert((f2.cmd == f.cmd) && (f2.src_node == f.src_node));
                ++accepted_total;
            }
        }
        else if (kind == 1U)
        {
            MotionCan_EmcyFrame_t f = {0};
            MotionCan_EmcyFrame_t f2 = {0};
            if (MotionCan_DecodeEmcy(raw, dlc, &f) == MOTION_CAN_OK)
            {
                assert(dlc == MOTION_CAN_DLC_EMCY);
                assert(MotionCan_EncodeEmcy(&f, re_buf, &re_dlc) == MOTION_CAN_OK);
                assert(re_dlc == dlc);
                assert(MotionCan_DecodeEmcy(re_buf, re_dlc, &f2) == MOTION_CAN_OK);
                assert((f2.fault_code == f.fault_code) &&
                       (f2.severity == f.severity) &&
                       (f2.aux_value == f.aux_value));
                ++accepted_total;
            }
        }
        else if (kind == 2U)
        {
            MotionCan_MitCmdFrame_t f = {0};
            MotionCan_MitCmdFrame_t f2 = {0};
            if (MotionCan_DecodeMitCmd(raw, dlc, &f) == MOTION_CAN_OK)
            {
                assert(dlc == MOTION_CAN_DLC_PDO);
                assert(isfinite(f.p_des_rad) && isfinite(f.v_des_rad_s) &&
                       isfinite(f.kp) && isfinite(f.kd) && isfinite(f.iq_ff_a));
                assert(MotionCan_EncodeMitCmd(&f, re_buf, &re_dlc) == MOTION_CAN_OK);
                assert(re_dlc == dlc);
                assert(memcmp(raw, re_buf, 8U) == 0);
                assert(MotionCan_DecodeMitCmd(re_buf, re_dlc, &f2) == MOTION_CAN_OK);
                assert(fabsf(f2.p_des_rad - f.p_des_rad) <= 1e-4f);
                assert(fabsf(f2.iq_ff_a - f.iq_ff_a) <= 1e-3f);
                ++accepted_total;
            }
        }
        else if (kind == 3U)
        {
            MotionCan_PosCmdFrame_t sentinel = {.seq = 0x5AU, .target_pos_mrad = 12345, .max_vel_crad_s = 777U};
            MotionCan_PosCmdFrame_t f = sentinel;
            MotionCan_PosCmdFrame_t f2 = {0};
            if ((iter & 3U) == 0U)
            {
                raw[1] = MOTION_CAN_POS_VER_FLAGS;
            }
            const MotionCan_Status_t st = MotionCan_DecodePosCmd(raw, dlc, &f);
            if (st == MOTION_CAN_OK)
            {
                assert(dlc == MOTION_CAN_DLC_PDO);
                assert((f.target_pos_mrad >= -MOTION_CAN_POS_LIMIT_MRAD) &&
                       (f.target_pos_mrad <= MOTION_CAN_POS_LIMIT_MRAD));
                assert(MotionCan_EncodePosCmd(&f, re_buf, &re_dlc) == MOTION_CAN_OK);
                assert(re_dlc == dlc);
                assert(memcmp(raw, re_buf, 8U) == 0);
                assert(MotionCan_DecodePosCmd(re_buf, re_dlc, &f2) == MOTION_CAN_OK);
                assert((f2.seq == f.seq) &&
                       (f2.target_pos_mrad == f.target_pos_mrad) &&
                       (f2.max_vel_crad_s == f.max_vel_crad_s));
                ++accepted_total;
            }
            else
            {
                assert(memcmp(&f, &sentinel, sizeof(f)) == 0);
            }
        }
        else if (kind == 4U)
        {
            MotionCan_FocFeedbackFrame_t f = {0};
            MotionCan_FocFeedbackFrame_t f2 = {0};
            if (MotionCan_DecodeFocFeedback(raw, dlc, &f) == MOTION_CAN_OK)
            {
                assert(dlc == MOTION_CAN_DLC_PDO);
                assert(MotionCan_EncodeFocFeedback(&f, re_buf, &re_dlc) == MOTION_CAN_OK);
                assert(re_dlc == dlc);
                assert(MotionCan_DecodeFocFeedback(re_buf, re_dlc, &f2) == MOTION_CAN_OK);
                assert((f2.seq == f.seq) && (f2.state == f.state) &&
                       (f2.fault_code == f.fault_code) && (f2.pos_mrad == f.pos_mrad) &&
                       (f2.vel_crad_s == f.vel_crad_s) && (f2.iq_ma == f.iq_ma));
                ++accepted_total;
            }
        }
        else if (kind == 5U)
        {
            MotionCan_StepperCmdFrame_t f = {0};
            MotionCan_StepperCmdFrame_t f2 = {0};
            if (MotionCan_DecodeStepperCmd(raw, dlc, &f) == MOTION_CAN_OK)
            {
                assert(dlc == MOTION_CAN_DLC_PDO);
                assert(MotionCan_EncodeStepperCmd(&f, re_buf, &re_dlc) == MOTION_CAN_OK);
                assert(re_dlc == dlc);
                assert(MotionCan_DecodeStepperCmd(re_buf, re_dlc, &f2) == MOTION_CAN_OK);
                assert((f2.seq == f.seq) && (f2.mode == f.mode) &&
                       (f2.flags == f.flags) && (f2.target_pos_001mm == f.target_pos_001mm) &&
                       (f2.max_freq_hz == f.max_freq_hz));
                ++accepted_total;
            }
        }
        else if (kind == 6U)
        {
            MotionCan_StepperFeedbackFrame_t f = {0};
            MotionCan_StepperFeedbackFrame_t f2 = {0};
            if (MotionCan_DecodeStepperFeedback(raw, dlc, &f) == MOTION_CAN_OK)
            {
                assert(dlc == MOTION_CAN_DLC_PDO);
                assert(MotionCan_EncodeStepperFeedback(&f, re_buf, &re_dlc) == MOTION_CAN_OK);
                assert(re_dlc == dlc);
                assert(MotionCan_DecodeStepperFeedback(re_buf, re_dlc, &f2) == MOTION_CAN_OK);
                assert((f2.seq == f.seq) && (f2.state == f.state) &&
                       (f2.fault_code == f.fault_code) &&
                       (f2.actual_pos_001mm == f.actual_pos_001mm) &&
                       (f2.step_err == f.step_err) && (f2.io_flags == f.io_flags));
                ++accepted_total;
            }
        }
        else if (kind == 7U)
        {
            MotionCan_CtrlFrame_t f = {0};
            MotionCan_CtrlFrame_t f2 = {0};
            if (MotionCan_DecodeCtrl(raw, dlc, &f) == MOTION_CAN_OK)
            {
                assert(dlc == MOTION_CAN_DLC_CTRL);
                assert(MotionCan_EncodeCtrl(&f, re_buf, &re_dlc) == MOTION_CAN_OK);
                assert(re_dlc == dlc);
                assert(MotionCan_DecodeCtrl(re_buf, re_dlc, &f2) == MOTION_CAN_OK);
                assert((f2.ctrl_cmd == f.ctrl_cmd) &&
                       (f2.sub_mode == f.sub_mode) &&
                       (f2.param == f.param));
                ++accepted_total;
            }
        }
        else
        {
            MotionCan_HeartbeatFrame_t f = {0};
            MotionCan_HeartbeatFrame_t f2 = {0};
            if (MotionCan_DecodeHeartbeat(raw, dlc, &f) == MOTION_CAN_OK)
            {
                assert(dlc == MOTION_CAN_DLC_HEARTBEAT);
                assert(MotionCan_EncodeHeartbeat(&f, re_buf, &re_dlc) == MOTION_CAN_OK);
                assert(re_dlc == dlc);
                assert(MotionCan_DecodeHeartbeat(re_buf, re_dlc, &f2) == MOTION_CAN_OK);
                assert((f2.master_state == f.master_state) && (f2.seq == f.seq));
                ++accepted_total;
            }
        }
    }

    assert(accepted_total > 1000U);
    printf("[PASS] proto fuzz+roundtrip 40000 iters (accepted=%u)\n", (unsigned)accepted_total);
}

static void assert_sm_invariants(const MotionCan_StateMachine_t *sm)
{
    assert((uint8_t)sm->state <= (uint8_t)MOTION_CAN_STATE_FAULT_LATCHED);
    assert(MotionCan_SmAllowsRpdoControl(sm) == (sm->state == MOTION_CAN_STATE_OP_ENABLED));
    assert(MotionCan_SmIsSafeDisabled(sm) ==
           ((sm->state == MOTION_CAN_STATE_INIT) ||
            (sm->state == MOTION_CAN_STATE_IDLE) ||
            (sm->state == MOTION_CAN_STATE_FAULT_LATCHED)));

    if (sm->state == MOTION_CAN_STATE_FAULT_LATCHED)
    {
        assert(sm->active_fault != MOTION_CAN_FAULT_NONE);
        assert(sm->first_fault != MOTION_CAN_FAULT_NONE);
    }
    else
    {
        assert(sm->active_fault == MOTION_CAN_FAULT_NONE);
        assert(sm->first_fault == MOTION_CAN_FAULT_NONE);
    }
}

static void assert_sm_deadlock_freedom(const MotionCan_StateMachine_t *orig)
{
    MotionCan_StateMachine_t copy = *orig;
    if (copy.state == MOTION_CAN_STATE_INIT)
    {
        assert(MotionCan_SmOnInitComplete(&copy) == MOTION_CAN_OK);
    }
    else if (copy.state == MOTION_CAN_STATE_FAULT_LATCHED)
    {
        MotionCan_SmSetFaultConditionPresent(&copy, false);
        assert(MotionCan_SmOnCtrlCmd(&copy, MOTION_CAN_CTRL_FAULT_RESET, 0U) == MOTION_CAN_OK);
    }
    else if (copy.state != MOTION_CAN_STATE_IDLE)
    {
        assert(MotionCan_SmOnCtrlCmd(&copy, MOTION_CAN_CTRL_DISABLE, 0U) == MOTION_CAN_OK);
    }
    assert(copy.state == MOTION_CAN_STATE_IDLE);
    assert_sm_invariants(&copy);
}

static void test_cia402_sm_property_and_exhaustive_reject(void)
{
    /* 1. Exhaustive (state x ctrl_cmd) legal/illegal transition check */
    const MotionCan_State_t all_states[6] = {
        MOTION_CAN_STATE_INIT,
        MOTION_CAN_STATE_IDLE,
        MOTION_CAN_STATE_HOMING,
        MOTION_CAN_STATE_OP_ENABLED,
        MOTION_CAN_STATE_QUICK_STOP,
        MOTION_CAN_STATE_FAULT_LATCHED
    };
    const MotionCan_CtrlCmd_t all_cmds[6] = {
        MOTION_CAN_CTRL_ENABLE,
        MOTION_CAN_CTRL_DISABLE,
        MOTION_CAN_CTRL_QUICK_STOP,
        MOTION_CAN_CTRL_FAULT_RESET,
        MOTION_CAN_CTRL_HOMING,
        MOTION_CAN_CTRL_SET_MODE
    };

    for (size_t si = 0U; si < 6U; ++si)
    {
        for (size_t ci = 0U; ci < 6U; ++ci)
        {
            MotionCan_StateMachine_t sm;
            MotionCan_SmInit(&sm);
            if (all_states[si] == MOTION_CAN_STATE_IDLE)
            {
                assert(MotionCan_SmOnInitComplete(&sm) == MOTION_CAN_OK);
            }
            else if (all_states[si] == MOTION_CAN_STATE_HOMING)
            {
                assert(MotionCan_SmOnInitComplete(&sm) == MOTION_CAN_OK);
                assert(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_HOMING, 0U) == MOTION_CAN_OK);
            }
            else if (all_states[si] == MOTION_CAN_STATE_OP_ENABLED)
            {
                assert(MotionCan_SmOnInitComplete(&sm) == MOTION_CAN_OK);
                assert(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_ENABLE, 0U) == MOTION_CAN_OK);
            }
            else if (all_states[si] == MOTION_CAN_STATE_QUICK_STOP)
            {
                assert(MotionCan_SmOnInitComplete(&sm) == MOTION_CAN_OK);
                assert(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_ENABLE, 0U) == MOTION_CAN_OK);
                assert(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_QUICK_STOP, 0U) == MOTION_CAN_OK);
            }
            else if (all_states[si] == MOTION_CAN_STATE_FAULT_LATCHED)
            {
                assert(MotionCan_SmOnFault(&sm, MOTION_CAN_FAULT_OCP_HW) == MOTION_CAN_OK);
            }

            const MotionCan_State_t before = sm.state;
            const MotionCan_Status_t st = MotionCan_SmOnCtrlCmd(&sm, all_cmds[ci], 5U);
            if (before == MOTION_CAN_STATE_FAULT_LATCHED)
            {
                /* fault_condition_present is still true: every ctrl_cmd MUST fail */
                assert(st == MOTION_CAN_ERR_INVALID_TRANSITION);
                assert(sm.state == MOTION_CAN_STATE_FAULT_LATCHED);
            }
            else if (before == MOTION_CAN_STATE_INIT)
            {
                assert(st == MOTION_CAN_ERR_INVALID_TRANSITION);
                assert(sm.state == MOTION_CAN_STATE_INIT);
            }
            assert_sm_invariants(&sm);
        }
    }

    /* 2. 50,000-step randomized state-machine property test */
    Prng32_t rng = {.state = 0x13579BDFUL};
    MotionCan_StateMachine_t sm;
    MotionCan_SmInit(&sm);
    assert_sm_invariants(&sm);

    for (uint32_t step = 0U; step < 50000U; ++step)
    {
        const MotionCan_State_t prev_state = sm.state;
        const MotionCan_FaultCode_t prev_first = sm.first_fault;
        const bool prev_present = sm.fault_condition_present;
        const uint32_t op = prng_range(&rng, 10U);

        if (op == 0U)
        {
            (void)MotionCan_SmOnInitComplete(&sm);
        }
        else if (op == 1U)
        {
            static const uint8_t fault_pool[] = {
                0x00U, 0x01U, 0x02U, 0x03U, 0x04U, 0x08U, 0x09U, 0x0AU, 0x0CU, 0x0DU, 0x0EU, 0x0FU, 0x55U, 0xFFU
            };
            const MotionCan_FaultCode_t code =
                (MotionCan_FaultCode_t)fault_pool[prng_range(&rng, (uint32_t)(sizeof(fault_pool) / sizeof(fault_pool[0])))];
            const MotionCan_Status_t st = MotionCan_SmOnFault(&sm, code);
            if ((code == MOTION_CAN_FAULT_NONE) || !MotionCan_IsValidFaultCode((uint8_t)code))
            {
                assert(st == MOTION_CAN_ERR_OUT_OF_RANGE);
                assert(sm.state == prev_state);
            }
            else if (MotionCan_GetFaultSeverity(code) == MOTION_CAN_SEV_FATAL_LATCH)
            {
                assert(st == MOTION_CAN_OK);
                assert(sm.state == MOTION_CAN_STATE_FAULT_LATCHED);
                assert(sm.fault_condition_present);
                if (prev_state == MOTION_CAN_STATE_FAULT_LATCHED)
                {
                    assert(sm.first_fault == prev_first);
                }
            }
        }
        else if (op == 2U)
        {
            MotionCan_SmSetFaultConditionPresent(&sm, (prng_next(&rng) & 1U) != 0U);
            /* Updating physical fault flag alone must NEVER auto-exit FAULT_LATCHED */
            if (prev_state == MOTION_CAN_STATE_FAULT_LATCHED)
            {
                assert(sm.state == MOTION_CAN_STATE_FAULT_LATCHED);
            }
        }
        else if (op == 3U)
        {
            const uint32_t pick = prng_range(&rng, 3U);
            const MotionCan_EstopCmd_t cmd =
                (pick == 0U) ? MOTION_CAN_ESTOP_LATCH
                             : ((pick == 1U) ? MOTION_CAN_ESTOP_SAFE_DISABLE : (MotionCan_EstopCmd_t)99U);
            const MotionCan_Status_t st = MotionCan_SmOnEstop(&sm, cmd);
            if (cmd == MOTION_CAN_ESTOP_LATCH)
            {
                assert(st == MOTION_CAN_OK);
                assert(sm.state == MOTION_CAN_STATE_FAULT_LATCHED);
                if (prev_state == MOTION_CAN_STATE_FAULT_LATCHED)
                {
                    assert(sm.first_fault == prev_first);
                }
            }
            else if (cmd == MOTION_CAN_ESTOP_SAFE_DISABLE)
            {
                assert(st == MOTION_CAN_OK);
                if (prev_state == MOTION_CAN_STATE_FAULT_LATCHED)
                {
                    assert(sm.state == MOTION_CAN_STATE_FAULT_LATCHED);
                    assert(sm.first_fault == prev_first);
                }
                else
                {
                    assert(MotionCan_SmIsSafeDisabled(&sm));
                }
            }
            else
            {
                assert(st == MOTION_CAN_ERR_OUT_OF_RANGE);
            }
        }
        else if (op >= 4U && op <= 7U)
        {
            const MotionCan_CtrlCmd_t cmd = (MotionCan_CtrlCmd_t)(1U + prng_range(&rng, 7U));
            const uint8_t sub = (uint8_t)prng_range(&rng, 16U);
            const MotionCan_Status_t st = MotionCan_SmOnCtrlCmd(&sm, cmd, sub);
            if ((prev_state == MOTION_CAN_STATE_FAULT_LATCHED) &&
                (cmd == MOTION_CAN_CTRL_FAULT_RESET) &&
                prev_present)
            {
                assert(st == MOTION_CAN_ERR_INVALID_TRANSITION);
                assert(sm.state == MOTION_CAN_STATE_FAULT_LATCHED);
            }
        }
        else if (op == 8U)
        {
            (void)MotionCan_SmOnHomingDone(&sm);
        }
        else
        {
            (void)MotionCan_SmOnQuickStopDone(&sm);
        }

        assert_sm_invariants(&sm);
        if ((step % 250U) == 0U)
        {
            assert_sm_deadlock_freedom(&sm);
        }
    }

    printf("[PASS] cia402 sm 50000 steps + exhaustive reject + deadlock freedom\n");
}

typedef struct
{
    uint32_t force_stop_cnt;
    uint32_t stop_pwm_cnt;
    uint32_t apply_lease_cnt;
} SafetyPortProbe_t;

static void probe_force_stop(void *ctx)
{
    ((SafetyPortProbe_t *)ctx)->force_stop_cnt += 1U;
}

static void probe_stop_pwm(void *ctx)
{
    ((SafetyPortProbe_t *)ctx)->stop_pwm_cnt += 1U;
}

static void probe_apply_lease(void *ctx, const BspStepperHw_Cmd_t *cmd, uint16_t lease_steps)
{
    (void)cmd;
    assert(lease_steps > 0U);
    ((SafetyPortProbe_t *)ctx)->apply_lease_cnt += 1U;
}

static void assert_bsp_safety_invariants(const BspSafetyGuard_t *g, const BspStepperLeaseState_t *hw)
{
    assert(g->safety_gen >= 1U);
    if (g->safety_inhibit)
    {
        assert(!hw->pwm_running);
        assert(!hw->en_active);
        assert(hw->lease_steps == 0U);
    }
    if (hw->pwm_running)
    {
        assert(!g->safety_inhibit);
        assert(hw->en_active);
        assert(hw->lease_steps > 0U);
    }
}

static void test_bsp_safety_guard_property(void)
{
    Prng32_t rng = {.state = 0xCAFEBABEUL};
    BspSafetyGuard_t guard;
    BspStepperLeaseState_t hw;
    SafetyPortProbe_t probe = {0};
    const BspSafetyPort_t port = {
        .ctx = &probe,
        .force_stop_hw = probe_force_stop,
        .stop_pwm_keep_en = probe_stop_pwm,
        .apply_lease_hw = probe_apply_lease
    };

    BspSafety_Init(&guard, &hw);
    assert_bsp_safety_invariants(&guard, &hw);

    uint32_t cyc = 0xFFFFF000UL; /* Start near 32-bit wraparound boundary */
    for (uint32_t step = 0U; step < 50000U; ++step)
    {
        const uint32_t prev_gen = guard.safety_gen;
        const bool prev_estop_latch = guard.estop_latch_pending;
        const uint32_t op = prng_range(&rng, 7U);

        if (op == 0U)
        {
            const BspSafetyEvent_t evt = (BspSafetyEvent_t)prng_range(&rng, 9U);
            const uint32_t stops_before = probe.force_stop_cnt;
            BspSafety_OnEvent(&guard, &hw, &port, evt, (uint8_t)prng_range(&rng, 128U));
            assert(guard.safety_inhibit);
            assert(guard.safety_gen == (prev_gen + 1U));
            assert(probe.force_stop_cnt == (stops_before + 1U));
            if (evt == BSP_SAFETY_EVT_SAFE_DISABLE && prev_estop_latch)
            {
                assert(guard.estop_latch_pending);
            }
        }
        else if (op == 1U)
        {
            BspSafety_ClearPendingFlags(&guard,
                                        (prng_next(&rng) & 1U) != 0U,
                                        (prng_next(&rng) & 1U) != 0U,
                                        (prng_next(&rng) & 1U) != 0U);
        }
        else if (op == 2U)
        {
            const bool match_gen = (prng_range(&rng, 4U) != 0U);
            const uint32_t exp_gen = match_gen ? guard.safety_gen : (guard.safety_gen - 1U);
            const bool hw_ok = (prng_range(&rng, 4U) != 0U);
            const bool any_flag = guard.estop_latch_pending ||
                                  guard.estop_level_active ||
                                  guard.rx_overflow_pending ||
                                  BspSafety_HasAnyTim5Fault(&guard);
            const bool ok = BspSafety_TryReleaseInhibit(&guard, exp_gen, hw_ok);
            if (!match_gen || !hw_ok || any_flag)
            {
                assert(!ok);
            }
            else
            {
                assert(ok);
                assert(!guard.safety_inhibit);
            }
        }
        else if (op == 3U || op == 4U)
        {
            const bool match_gen = (prng_range(&rng, 5U) != 0U);
            const uint32_t exp_gen = match_gen ? guard.safety_gen : (guard.safety_gen + 1U);
            BspStepperHw_Cmd_t cmd;
            cmd.en_out = (prng_range(&rng, 6U) != 0U);
            cmd.dir_out = (uint8_t)prng_range(&rng, 2U);
            cmd.arr = (uint16_t)(199U + prng_range(&rng, 1800U));
            cmd.ccr1 = BSP_SAFETY_TIM5_CCR1_US;
            const int32_t delta = (int32_t)prng_range(&rng, 40U) - 5;
            cmd.stop_cmd_step = (cmd.dir_out == BSP_STEPPER_DIR_FWD) ? (hw.cmd_step + delta) : (hw.cmd_step - delta);
            cmd.max_lease_steps = (uint16_t)prng_range(&rng, 16U);

            const bool should_reject = guard.safety_inhibit || !match_gen || !cmd.en_out;
            const bool ok = BspSafety_CommitLease(&guard, &hw, &port, exp_gen, &cmd);
            if (should_reject)
            {
                assert(!ok);
                assert(!hw.pwm_running && !hw.en_active && (hw.lease_steps == 0U));
            }
            else
            {
                assert(ok);
                hw.expected_cc1_cyc = cyc + ((uint32_t)hw.active_period_us * BSP_SAFETY_CYC_PER_US);
            }
        }
        else if (op == 5U)
        {
            const bool was_running = hw.pwm_running;
            const uint16_t lease_before = hw.lease_steps;
            const uint16_t period_before = hw.active_period_us;
            const bool inject_overrun = (prng_range(&rng, 8U) == 0U);
            const uint32_t jitter = inject_overrun ? (2500U * BSP_SAFETY_CYC_PER_US) : (prng_range(&rng, 5U) * BSP_SAFETY_CYC_PER_US);
            cyc = hw.expected_cc1_cyc + jitter;
            const uint16_t frozen_cnt = (prng_range(&rng, 4U) == 0U) ? 2U : 12U;
            const bool isr_ok = BspSafety_OnTim5Cc1Isr(&guard, &hw, &port, cyc, frozen_cnt);
            if (was_running && (lease_before == 1U) &&
                ((uint32_t)period_before > ((uint32_t)BSP_SAFETY_TIM5_CCR1_US + BSP_SAFETY_TIM5_MARGIN_US)) &&
                !inject_overrun &&
                (frozen_cnt < BSP_SAFETY_TIM5_CCR1_US))
            {
                assert(!isr_ok);
                assert(guard.tim5_overrun_latched);
                assert(guard.safety_inhibit);
                assert(!hw.normal_lease_exhausted);
            }
        }
        else
        {
            (void)BspSafety_On1msStallCheck(&guard, &hw, &port, (prng_range(&rng, 3U) != 0U));
        }

        assert(guard.safety_gen >= prev_gen);
        assert_bsp_safety_invariants(&guard, &hw);

        /* Periodic deadlock-freedom check on snapshot copy */
        if ((step % 500U) == 0U)
        {
            BspSafetyGuard_t g_copy = guard;
            BspStepperLeaseState_t hw_copy = hw;
            BspSafety_OnEvent(&g_copy, &hw_copy, NULL, BSP_SAFETY_EVT_SAFE_DISABLE, 0U);
            BspSafety_ClearPendingFlags(&g_copy, true, true, true);
            assert(BspSafety_TryReleaseInhibit(&g_copy, g_copy.safety_gen, true));
            assert(!g_copy.safety_inhibit);
        }
    }

    printf("[PASS] bsp_safety_f4 50000 steps + cyccnt wraparound + deadlock freedom\n");
}

static void run_hub_master_fuzz(bool dual, uint32_t seed)
{
    Prng32_t rng = {.state = seed};
    HubMaster_t hub;
    HubMaster_Init(&hub, dual);

    uint32_t now_ms = 0U;
    uint32_t fault_gen = 0U;
    bool safety_latch = false;
    uint8_t fb_seq_foc = 0U;
    uint8_t fb_seq_stp = 0U;

    for (uint32_t step = 0U; step < 10000U; ++step)
    {
        now_ms += 5U;
        const uint32_t prev_hub_gen = hub.fault_gen;

        HubInput_t in = {0};
        in.now_ms = now_ms;
        in.bus_off = (prng_range(&rng, 40U) == 0U);
        in.tx_quiet = (prng_range(&rng, 3U) != 0U);

        if (prng_range(&rng, 60U) == 0U)
        {
            safety_latch = true;
            fault_gen += 1U;
            in.fault.code = MOTION_CAN_FAULT_ESTOP_BROADCAST;
            in.fault.node = MOTION_CAN_NODE_BROADCAST;
            in.fault.ms = now_ms;
        }
        in.safety_latch = safety_latch;
        in.fault_gen = fault_gen;

        HubRx_t rx_buf[2];
        uint8_t rx_cnt = 0U;
        if (prng_range(&rng, 2U) == 0U)
        {
            MotionCan_FocFeedbackFrame_t fb = {
                .seq = (uint8_t)(fb_seq_foc++ & 0x0FU),
                .state = (MotionCan_State_t)prng_range(&rng, 6U),
                .fault_code = MOTION_CAN_FAULT_NONE,
                .pos_mrad = (int16_t)(prng_range(&rng, 2000U) - 1000U),
                .vel_crad_s = 0,
                .iq_ma = 0
            };
            if (fb.state == MOTION_CAN_STATE_FAULT_LATCHED)
            {
                fb.fault_code = MOTION_CAN_FAULT_OCP_SW;
            }
            rx_buf[rx_cnt].id = MOTION_CAN_ID_TPDO1_FOC;
            rx_buf[rx_cnt].rx_tick_ms = now_ms;
            rx_buf[rx_cnt].gen = fault_gen;
            (void)MotionCan_EncodeFocFeedback(&fb, rx_buf[rx_cnt].data, &rx_buf[rx_cnt].dlc);
            ++rx_cnt;
        }
        if (dual && (prng_range(&rng, 2U) == 0U))
        {
            MotionCan_StepperFeedbackFrame_t sfb = {
                .seq = (uint8_t)(fb_seq_stp++ & 0x0FU),
                .state = (MotionCan_State_t)prng_range(&rng, 6U),
                .fault_code = MOTION_CAN_FAULT_NONE,
                .actual_pos_001mm = (uint16_t)prng_range(&rng, HUB_STROKE_001MM),
                .step_err = 0,
                .io_flags = MOTION_CAN_STEPPER_IO_HOMED
            };
            if (sfb.state == MOTION_CAN_STATE_FAULT_LATCHED)
            {
                sfb.fault_code = MOTION_CAN_FAULT_HARD_LIMIT;
            }
            rx_buf[rx_cnt].id = MOTION_CAN_ID_TPDO1_STEPPER;
            rx_buf[rx_cnt].rx_tick_ms = now_ms;
            rx_buf[rx_cnt].gen = fault_gen;
            (void)MotionCan_EncodeStepperFeedback(&sfb, rx_buf[rx_cnt].data, &rx_buf[rx_cnt].dlc);
            ++rx_cnt;
        }
        in.rx = rx_buf;
        in.rx_count = rx_cnt;

        if (prng_range(&rng, 4U) == 0U)
        {
            in.cmd.kind = (HubCommandKind_t)prng_range(&rng, 8U);
            in.cmd.node = (uint8_t)(1U + prng_range(&rng, 2U));
            in.cmd.epoch = hub.cmd_epoch;
            in.cmd.pos_mrad = (int32_t)prng_range(&rng, 200000U) - 100000;
            in.cmd.max_vel_crad_s = 500U;
            in.cmd.pos_001mm = (uint16_t)prng_range(&rng, HUB_STROKE_001MM);
            in.cmd.freq_hz = 1000U;
        }

        if ((hub.token != 0U) && (prng_range(&rng, 3U) == 0U))
        {
            in.done.token = hub.token;
            in.done.gen = fault_gen;
            in.done.ms = now_ms;
            in.done.sent = (prng_range(&rng, 5U) != 0U);
        }

        HubOutput_t out = {0};
        HubMaster_Step5ms(&hub, &in, &out);

        /* Core invariants */
        assert(out.count <= HUB_MAX_TX_PER_STEP);
        assert((uint8_t)hub.state <= (uint8_t)MOTION_CAN_STATE_FAULT_LATCHED);
        assert(hub.fault_gen >= prev_hub_gen);
        if (in.bus_off)
        {
            assert(!out.release_latch);
        }
        if (hub.state == MOTION_CAN_STATE_FAULT_LATCHED)
        {
            assert(!hub.moving);
            for (uint8_t i = 0U; i < out.count; ++i)
            {
                assert(out.tx[i].id != MOTION_CAN_ID_RPDO2_POS_FOC);
                assert(out.tx[i].id != MOTION_CAN_ID_RPDO1_STEPPER);
            }
        }
        if (out.release_latch)
        {
            safety_latch = false;
            HubMaster_ReleaseConfirmed(&hub, fault_gen);
        }
    }
}

static void test_hub_master_property(void)
{
    run_hub_master_fuzz(false, 0x9E3779B9UL);
    run_hub_master_fuzz(true, 0x85EBCA6BUL);
    printf("[PASS] hub_master 20000 steps (single+dual) safety invariants\n");
}

int main(void)
{
    test_proto_fuzz_and_roundtrip_property();
    test_cia402_sm_property_and_exhaustive_reject();
    test_bsp_safety_guard_property();
    test_hub_master_property();
    printf("[PASS] property invariants total 160000 deterministic PRNG steps\n");
    return 0;
}
