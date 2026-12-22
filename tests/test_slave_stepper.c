#include "slave_stepper.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(cond)                                                              \
    do                                                                           \
    {                                                                            \
        if (!(cond))                                                             \
        {                                                                        \
            fprintf(stderr, "CHECK failed: %s (%s:%d)\n", #cond, __FILE__, __LINE__); \
            exit(1);                                                             \
        }                                                                        \
    } while (0)

static void send_hb(SlaveStepper_t *st, BspSafetyGuard_t *g, CanF4Core_t *can,
                    uint8_t seq, uint32_t order, uint32_t now_ms)
{
    MotionCan_HeartbeatFrame_t f;
    uint8_t data[8];
    uint8_t dlc = 0U;

    f.master_state = MOTION_CAN_STATE_IDLE;
    f.seq = seq;
    CHECK(MotionCan_EncodeHeartbeat(&f, data, &dlc) == MOTION_CAN_OK);
    (void)SlaveStepper_OnCanRx(st, g, can, MOTION_CAN_ID_HEARTBEAT, data, dlc, order, now_ms);
}

static bool send_ctrl(SlaveStepper_t *st, BspSafetyGuard_t *g, CanF4Core_t *can,
                      MotionCan_CtrlCmd_t cmd, uint8_t sub_mode,
                      uint32_t order, uint32_t now_ms)
{
    MotionCan_CtrlFrame_t f;
    uint8_t data[8];
    uint8_t dlc = 0U;

    f.ctrl_cmd = cmd;
    f.sub_mode = sub_mode;
    f.param = 0U;
    CHECK(MotionCan_EncodeCtrl(&f, data, &dlc) == MOTION_CAN_OK);
    return SlaveStepper_OnCanRx(st, g, can, MOTION_CAN_ID_CTRL_STEPPER, data, dlc, order, now_ms);
}

static bool send_rpdo(SlaveStepper_t *st, BspSafetyGuard_t *g, CanF4Core_t *can,
                      uint8_t seq, MotionCan_StepperMode_t mode, uint8_t flags,
                      uint16_t target_001mm, uint16_t max_freq_hz,
                      uint32_t order, uint32_t now_ms)
{
    MotionCan_StepperCmdFrame_t f;
    uint8_t data[8];
    uint8_t dlc = 0U;

    f.seq = seq;
    f.mode = mode;
    f.flags = flags;
    f.target_pos_001mm = target_001mm;
    f.max_freq_hz = max_freq_hz;
    CHECK(MotionCan_EncodeStepperCmd(&f, data, &dlc) == MOTION_CAN_OK);
    return SlaveStepper_OnCanRx(st, g, can, MOTION_CAN_ID_RPDO1_STEPPER, data, dlc, order, now_ms);
}

static bool send_estop(SlaveStepper_t *st, BspSafetyGuard_t *g, CanF4Core_t *can,
                       MotionCan_EstopCmd_t cmd, uint8_t src_node,
                       uint32_t order, uint32_t now_ms)
{
    MotionCan_EstopFrame_t f;
    uint8_t data[8];
    uint8_t dlc = 0U;

    f.cmd = cmd;
    f.src_node = src_node;
    CHECK(MotionCan_EncodeEstop(&f, data, &dlc) == MOTION_CAN_OK);
    return SlaveStepper_OnEstopFrame(st, g, can, data, dlc, order, now_ms);
}

static void push_quiet_samples(SlaveStepper_t *st, BspSafetyGuard_t *g, CanF4Core_t *can,
                               uint16_t raw16, int32_t actual_step, bool pb13_low,
                               uint32_t start_ms, uint32_t count)
{
    uint32_t i;
    for (i = 0U; i < count; ++i)
    {
        SlaveStepper_On1msSample(st, g, can, raw16, actual_step, pb13_low, start_ms + i);
    }
}

/* 组 1：不可覆盖首次断电基准、新鲜 21 样停稳门禁与回零提交前抢占反例 */
static void test_disable_baseline_locked_and_fresh_standstill_gate(void)
{
    SlaveStepper_t st;
    BspSafetyGuard_t guard;
    BspStepperLeaseState_t hw;
    CanF4Core_t can;
    uint32_t t = 100U;
    uint32_t order = 1U;
    uint32_t entry_gen;

    SlaveStepper_Init(&st, false);
    BspSafety_Init(&guard, &hw);
    CanF4Core_Init(&can);

    /* 上电心跳联机并完成 21 样新鲜停稳，先走一次回零提交获得 homed=true */
    send_hb(&st, &guard, &can, 1U, order++, t);
    push_quiet_samples(&st, &guard, &can, 1000U, 0, false, t, 21U);
    t += 21U;
    CHECK(st.post_disable_recheck_pending == false);
    CHECK(send_ctrl(&st, &guard, &can, MOTION_CAN_CTRL_HOMING, 0U, order++, t));
    CHECK(st.sm.state == MOTION_CAN_STATE_HOMING);
    CHECK(st.pb2_en == true);
    CHECK(st.disable_baseline_locked == false);

    /* 回零静置期反例：最终提交前发生安全 ISR 抢占（safety_gen 递增），必须拒绝置零 */
    entry_gen = guard.safety_gen;
    guard.safety_gen++;
    CHECK(SlaveStepper_TryCommitHomingDone(&st, &guard, entry_gen, t) == false);
    CHECK(st.homed == false);
    CHECK(st.sm.state == MOTION_CAN_STATE_HOMING);

    /* 无抢占时最终原子提交成功，自动退 IDLE 并进入断电停稳门禁 */
    entry_gen = guard.safety_gen;
    CHECK(SlaveStepper_TryCommitHomingDone(&st, &guard, entry_gen, t) == true);
    CHECK(st.homed == true);
    CHECK(st.sm.state == MOTION_CAN_STATE_IDLE);
    CHECK(st.pb2_en == false);
    CHECK(st.post_disable_recheck_pending == true);
    CHECK(st.disable_baseline_locked == true);

    /* 20 样仍拒 ENABLE，第 21 样放行 */
    push_quiet_samples(&st, &guard, &can, 1000U, 0, false, t + 1U, 20U);
    CHECK(st.post_disable_recheck_pending == true);
    CHECK(send_ctrl(&st, &guard, &can, MOTION_CAN_CTRL_ENABLE, 0U, order++, t + 20U) == false);
    /* 注入丢样 dt=2 ms：清零重计，再补 20 样仍未满 21 样 */
    SlaveStepper_On1msSample(&st, &guard, &can, 1000U, 0, false, t + 22U);
    CHECK(st.standstill.valid_samples == 1U);
    push_quiet_samples(&st, &guard, &can, 1000U, 0, false, t + 23U, 19U);
    CHECK(st.post_disable_recheck_pending == true);
    SlaveStepper_On1msSample(&st, &guard, &can, 1000U, 0, false, t + 42U);
    CHECK(st.post_disable_recheck_pending == false);
    t += 43U;

    /* 使能进 OP_ENABLED 并移动到 actual=1000，预填 21 样静止 HOLD 样本 */
    CHECK(send_ctrl(&st, &guard, &can, MOTION_CAN_CTRL_ENABLE, 0U, order++, t));
    CHECK(st.sm.state == MOTION_CAN_STATE_OP_ENABLED);
    CHECK(st.pb2_en == true);
    CHECK(st.disable_baseline_locked == false);
    st.cmd_step = 1000;
    push_quiet_samples(&st, &guard, &can, 2000U, 1000, false, t + 1U, 21U);
    t += 22U;
    CHECK(StepperStandstill_IsQuiet(&st.standstill) == true);

    /* 立即 CMD_DISABLE：严禁复用断电前 HOLD 21 样，必须清零并拒绝立刻重带电 */
    CHECK(send_ctrl(&st, &guard, &can, MOTION_CAN_CTRL_DISABLE, 0U, order++, t));
    CHECK(st.sm.state == MOTION_CAN_STATE_IDLE);
    CHECK(st.pb2_en == false);
    CHECK(st.standstill.valid_samples == 0U);
    CHECK(st.post_disable_recheck_pending == true);
    CHECK(st.disable_baseline_locked == true);
    CHECK(st.disable_actual_step == 1000);
    CHECK(send_ctrl(&st, &guard, &can, MOTION_CAN_CTRL_ENABLE, 0U, order++, t) == false);

    /* 反例（重复急停不覆盖首次基准）：滑行至 1012 并满 21 样结案，PB2 仍为 0 */
    push_quiet_samples(&st, &guard, &can, 2024U, 1012, false, t + 1U, 21U);
    t += 22U;
    CHECK(st.post_disable_recheck_pending == false);
    CHECK(st.homed == true);
    CHECK(st.disable_baseline_locked == true);
    CHECK(st.disable_actual_step == 1000);

    /* 再次收到 ESTOP_LATCH + SAFE_DISABLE，绝对不可把 disable_actual_step 改写为 1012 */
    CHECK(send_estop(&st, &guard, &can, MOTION_CAN_ESTOP_LATCH, 0U, order++, t));
    CHECK(st.sm.state == MOTION_CAN_STATE_FAULT_LATCHED);
    CHECK(st.disable_actual_step == 1000);
    CHECK(st.disable_baseline_locked == true);
    CHECK(send_estop(&st, &guard, &can, MOTION_CAN_ESTOP_SAFE_DISABLE, 0U, order++, t + 1U));
    CHECK(st.sm.state == MOTION_CAN_STATE_FAULT_LATCHED); /* SAFE_DISABLE 绝不解锁 */
    CHECK(st.disable_actual_step == 1000);

    /* 模拟确认 EMCY 发送完成并满 200 ms + 21 样停稳，执行 FAULT_RESET 回 IDLE */
    can.pending_emcy_mask = 0U;
    can.emcy_in_flight = false;
    push_quiet_samples(&st, &guard, &can, 2024U, 1012, false, t + 2U, 205U);
    t += 208U;
    CHECK(send_ctrl(&st, &guard, &can, MOTION_CAN_CTRL_FAULT_RESET, 0U, order++, t));
    CHECK(st.sm.state == MOTION_CAN_STATE_IDLE);
    CHECK(st.pb2_en == false);
    CHECK(st.disable_baseline_locked == true); /* PB2 仍低，基准锁必须维持 */
    CHECK(st.disable_actual_step == 1000);

    /* 断电态再滑行到 1024：|1024 - 1000| = 24 > 20，必立即清 homed=false */
    SlaveStepper_On1msSample(&st, &guard, &can, 2048U, 1024, false, t + 1U);
    CHECK(st.homed == false);
}

/* 组 2：同拍看门狗先判超时、遍历相位 φ∈[0,9] 的 1000/5000 Hz QUICK_STOP 精确区间与抢占 */
static void test_watchdogs_same_tick_priority_and_qstop_intervals(void)
{
    uint32_t phi;
    uint32_t delta_sr;

    /* 1. 同拍 300 ms 正常刷新 vs 301/302 ms 先判超时 */
    {
        SlaveStepper_t st;
        BspSafetyGuard_t guard;
        BspStepperLeaseState_t hw;
        CanF4Core_t can;

        SlaveStepper_Init(&st, false);
        BspSafety_Init(&guard, &hw);
        CanF4Core_Init(&can);

        send_hb(&st, &guard, &can, 1U, 1U, 1000U);
        SlaveStepper_CheckWatchdogs(&st, &guard, &can, 1300U);
        CHECK(st.sm.state == MOTION_CAN_STATE_IDLE);
        send_hb(&st, &guard, &can, 2U, 2U, 1300U); /* 300 ms 正常刷新 */
        CHECK(st.t_sess_ms == 1300U);

        /* 1601 ms (dt=301 ms)：同拍先判超时，锁存 0x0C 抢在后续心跳之前 */
        SlaveStepper_CheckWatchdogs(&st, &guard, &can, 1601U);
        CHECK(st.sm.state == MOTION_CAN_STATE_FAULT_LATCHED);
        CHECK(st.sm.first_fault == MOTION_CAN_FAULT_CAN_WDG_TIMEOUT);
    }

    /* 2. 遍历控制相位 φ ∈ [0, 9] 与 Delta_sr ∈ {0, 5}：1000 Hz 必先回 IDLE 再 301 ms 锁 0x0C */
    for (phi = 0U; phi < 10U; ++phi)
    {
        for (delta_sr = 0U; delta_sr <= 5U; delta_sr += 5U)
        {
            SlaveStepper_t st;
            BspSafetyGuard_t guard;
            BspStepperLeaseState_t hw;
            CanF4Core_t can;
            uint32_t t_rpdo = 1000U;
            uint32_t t_sess = t_rpdo + delta_sr;
            uint32_t t;
            uint32_t exited_idle_at = 0U;
            uint32_t faulted_at = 0U;

            SlaveStepper_Init(&st, false);
            BspSafety_Init(&guard, &hw);
            CanF4Core_Init(&can);

            st.sm.state = MOTION_CAN_STATE_OP_ENABLED;
            st.pb2_en = true;
            st.homed = true;
            st.disable_baseline_locked = false;
            st.post_disable_recheck_pending = false;
            st.can_session_active = true;
            st.hb_synced = true;
            st.t_rpdo_ms = t_rpdo;
            st.t_sess_ms = t_rpdo;
            st.cmd_step = 10000;
            st.actual_step = 10000;
            st.cur_dir = STEPPER_DIR_FWD;
            st.cur_freq_hz = 1000U;

            for (t = t_rpdo + 1U; t <= t_sess + 305U; ++t)
            {
                if ((delta_sr > 0U) && (t == t_sess))
                {
                    st.t_sess_ms = t;
                }
                SlaveStepper_CheckWatchdogs(&st, &guard, &can, t);
                if (st.sm.state == MOTION_CAN_STATE_FAULT_LATCHED)
                {
                    faulted_at = t;
                    break;
                }
                /* 控制拍对齐于 t_rpdo + 51 + phi + 10*k */
                if ((t >= (t_rpdo + 51U + phi)) &&
                    (((t - (t_rpdo + 51U + phi)) % 10U) == 0U))
                {
                    SlaveStepper_On10msControlTick(&st, &guard, &can, t);
                }
                /* 零发步后机械已静止，持续喂入静止编码器采样 */
                SlaveStepper_On1msSample(&st, &guard, &can, 5000U, 10000, false, t);
                if ((exited_idle_at == 0U) && (st.sm.state == MOTION_CAN_STATE_IDLE))
                {
                    exited_idle_at = t;
                }
            }

            CHECK(exited_idle_at == (t_rpdo + 132U + phi));
            CHECK((exited_idle_at >= (t_rpdo + 132U)) && (exited_idle_at < (t_rpdo + 142U)));
            CHECK(faulted_at == (t_sess + 301U));
            CHECK(st.sm.first_fault == MOTION_CAN_FAULT_CAN_WDG_TIMEOUT);
        }
    }

    /* 3. 遍历 φ ∈ [0, 9] 与 Delta_sr ∈ {0, 5}：5000 Hz 必在 t_sess + 301 ms 仍处 QUICK_STOP 被抢占 */
    for (phi = 0U; phi < 10U; ++phi)
    {
        for (delta_sr = 0U; delta_sr <= 5U; delta_sr += 5U)
        {
            SlaveStepper_t st;
            BspSafetyGuard_t guard;
            BspStepperLeaseState_t hw;
            CanF4Core_t can;
            uint32_t t_rpdo = 2000U;
            uint32_t t_sess = t_rpdo + delta_sr;
            uint32_t t;
            MotionCan_State_t state_before_fault = MOTION_CAN_STATE_INIT;
            uint32_t faulted_at = 0U;

            SlaveStepper_Init(&st, false);
            BspSafety_Init(&guard, &hw);
            CanF4Core_Init(&can);

            st.sm.state = MOTION_CAN_STATE_OP_ENABLED;
            st.pb2_en = true;
            st.homed = true;
            st.disable_baseline_locked = false;
            st.post_disable_recheck_pending = false;
            st.can_session_active = true;
            st.hb_synced = true;
            st.t_rpdo_ms = t_rpdo;
            st.t_sess_ms = t_rpdo;
            st.cmd_step = 10000;
            st.actual_step = 10000;
            st.cur_dir = STEPPER_DIR_FWD;
            st.cur_freq_hz = 5000U;

            for (t = t_rpdo + 1U; t <= t_sess + 305U; ++t)
            {
                if ((delta_sr > 0U) && (t == t_sess))
                {
                    st.t_sess_ms = t;
                }
                state_before_fault = st.sm.state;
                SlaveStepper_CheckWatchdogs(&st, &guard, &can, t);
                if (st.sm.state == MOTION_CAN_STATE_FAULT_LATCHED)
                {
                    faulted_at = t;
                    break;
                }
                if ((t >= (t_rpdo + 51U + phi)) &&
                    (((t - (t_rpdo + 51U + phi)) % 10U) == 0U))
                {
                    SlaveStepper_On10msControlTick(&st, &guard, &can, t);
                }
                SlaveStepper_On1msSample(&st, &guard, &can, 5000U, 10000, false, t);
            }

            CHECK(state_before_fault == MOTION_CAN_STATE_QUICK_STOP);
            CHECK(faulted_at == (t_sess + 301U));
            CHECK(st.sm.first_fault == MOTION_CAN_FAULT_CAN_WDG_TIMEOUT);
        }
    }

    /* 4. 仅停 RPDO 保心跳：5000 Hz 在 [332, 342) ms 内正常回 IDLE 且不锁故障 */
    {
        SlaveStepper_t st;
        BspSafetyGuard_t guard;
        BspStepperLeaseState_t hw;
        CanF4Core_t can;
        uint32_t t_rpdo = 3000U;
        uint32_t t;
        uint32_t exited_idle_at = 0U;

        SlaveStepper_Init(&st, false);
        BspSafety_Init(&guard, &hw);
        CanF4Core_Init(&can);

        st.sm.state = MOTION_CAN_STATE_OP_ENABLED;
        st.pb2_en = true;
        st.homed = true;
        st.can_session_active = true;
        st.hb_synced = true;
        st.t_rpdo_ms = t_rpdo;
        st.t_sess_ms = t_rpdo;
        st.cmd_step = 10000;
        st.actual_step = 10000;
        st.cur_freq_hz = 5000U;

        for (t = t_rpdo + 1U; t <= t_rpdo + 360U; ++t)
        {
            if (((t - t_rpdo) % 100U) == 0U)
            {
                st.t_sess_ms = t; /* 保持 10 Hz 心跳不断 */
            }
            SlaveStepper_CheckWatchdogs(&st, &guard, &can, t);
            if ((t >= (t_rpdo + 51U + 4U)) && (((t - (t_rpdo + 55U)) % 10U) == 0U))
            {
                SlaveStepper_On10msControlTick(&st, &guard, &can, t);
            }
            SlaveStepper_On1msSample(&st, &guard, &can, 5000U, 10000, false, t);
            if ((exited_idle_at == 0U) && (st.sm.state == MOTION_CAN_STATE_IDLE))
            {
                exited_idle_at = t;
                break;
            }
        }
        CHECK(exited_idle_at == (t_rpdo + 332U + 4U));
        CHECK(st.sm.state == MOTION_CAN_STATE_IDLE);
        CHECK(st.fault_bitmap == 0U);
    }

    /* 5. 人工注入 QUICK_STOP 高速减速中（cur_freq > 500 Hz）被 301 ms 会话狗抢占 */
    {
        SlaveStepper_t st;
        BspSafetyGuard_t guard;
        BspStepperLeaseState_t hw;
        CanF4Core_t can;

        SlaveStepper_Init(&st, false);
        BspSafety_Init(&guard, &hw);
        CanF4Core_Init(&can);

        st.sm.state = MOTION_CAN_STATE_QUICK_STOP;
        st.pb2_en = true;
        st.can_session_active = true;
        st.t_sess_ms = 1000U;
        st.cur_freq_hz = 2600U;
        SlaveStepper_CheckWatchdogs(&st, &guard, &can, 1301U);
        CHECK(st.sm.state == MOTION_CAN_STATE_FAULT_LATCHED);
        CHECK(st.pb2_en == false);
        CHECK(st.cur_freq_hz == 0U);
        CHECK(st.sm.first_fault == MOTION_CAN_FAULT_CAN_WDG_TIMEOUT);
    }
}

/* 组 3：心跳重锚超 250 ms 持续禁入、配置 B 上电低电平与逐故障复位门禁 */
static void test_reanchor_config_b_and_per_fault_reset(void)
{
    SlaveStepper_t st;
    BspSafetyGuard_t guard;
    BspStepperLeaseState_t hw;
    CanF4Core_t can;
    uint32_t order = 1U;
    uint8_t bad_ctrl[8] = {MOTION_CAN_CTRL_SET_MODE, 0U, 0U, 0U, 0U, 0U, 1U, 0U};

    /* 1. 配置 B 上电即低电平 PB13==LOW：无需边沿直接锁 HARD_LIMIT 0x08 */
    SlaveStepper_Init(&st, true);
    BspSafety_Init(&guard, &hw);
    CanF4Core_Init(&can);

    send_hb(&st, &guard, &can, 10U, order++, 100U);
    SlaveStepper_On1msSample(&st, &guard, &can, 0U, 0, true, 101U);
    CHECK(st.sm.state == MOTION_CAN_STATE_FAULT_LATCHED);
    CHECK(st.sm.first_fault == MOTION_CAN_FAULT_HARD_LIMIT);
    CHECK(guard.safety_inhibit == true);
    CHECK(CanF4Core_HasPendingEmcy(&can) == true);

    /* PB13 释放 < 20 ms 或 EMCY 未确认，均拒绝 FAULT_RESET */
    push_quiet_samples(&st, &guard, &can, 0U, 0, true, 102U, 200U);
    push_quiet_samples(&st, &guard, &can, 0U, 0, false, 302U, 19U);
    CHECK(st.pb13_high_ms == 19U);
    CHECK(send_ctrl(&st, &guard, &can, MOTION_CAN_CTRL_FAULT_RESET, 0U, order++, 320U) == false);

    /* PB13 高电平满 20 ms，但 EMCY 仍待发 -> 仍拒 FAULT_RESET */
    SlaveStepper_On1msSample(&st, &guard, &can, 0U, 0, false, 321U);
    CHECK(st.pb13_high_ms == 20U);
    CHECK(send_ctrl(&st, &guard, &can, MOTION_CAN_CTRL_FAULT_RESET, 0U, order++, 321U) == false);

    /* EMCY 确认完成（TXOK==1）后，FAULT_RESET 放行回 IDLE */
    can.pending_emcy_mask = 0U;
    can.emcy_in_flight = false;
    CHECK(send_ctrl(&st, &guard, &can, MOTION_CAN_CTRL_FAULT_RESET, 0U, order++, 322U) == true);
    CHECK(st.sm.state == MOTION_CAN_STATE_IDLE);
    CHECK(st.pb2_en == false);

    /* 2. B6..B7 非零必须拒绝 */
    CHECK(SlaveStepper_OnCanRx(&st, &guard, &can, MOTION_CAN_ID_CTRL_STEPPER,
                                bad_ctrl, 8U, order++, 323U) == false);

    /* 3. 心跳重锚超 250 ms 持续禁入 HOMING/ENABLE */
    send_hb(&st, &guard, &can, 20U, order++, 400U);
    CHECK(st.hb_synced == true);
    /* 主站重启发回退滚码 seq=1 -> 立即清 hb_synced 并启动重锚 */
    send_hb(&st, &guard, &can, 1U, order++, 450U);
    CHECK(st.hb_synced == false);
    CHECK(st.hb_reanchor_pending == true);
    CHECK(send_ctrl(&st, &guard, &can, MOTION_CAN_CTRL_HOMING, 0U, order++, 460U) == false);

    /* 超过 250 ms（450 + 251 = 701 ms）未收到 seq=2 -> 清 pending 但保持 hb_synced=false */
    SlaveStepper_CheckWatchdogs(&st, &guard, &can, 701U);
    CHECK(st.hb_reanchor_pending == false);
    CHECK(st.hb_synced == false);
    CHECK(send_ctrl(&st, &guard, &can, MOTION_CAN_CTRL_HOMING, 0U, order++, 701U) == false);

    /* 再次发起双帧重锚并在 [20, 250] ms 窗内收到 seq+1，恢复 hb_synced=true */
    send_hb(&st, &guard, &can, 5U, order++, 710U);
    CHECK(st.hb_synced == false);
    send_hb(&st, &guard, &can, 6U, order++, 760U); /* dt=50 ms ∈ [20, 250] */
    CHECK(st.hb_synced == true);
    CHECK(st.hb_reanchor_pending == false);

    /* 4. 0x202 在 IDLE 下严格忽略，在 OP_ENABLED 下 HOLD 刷新 51 ms 运动狗 */
    CHECK(send_rpdo(&st, &guard, &can, 1U, MOTION_CAN_STEPPER_MODE_HOLD, 0U, 0U, 0U, order++, 765U) == false);
    st.homed = true;
    CHECK(send_ctrl(&st, &guard, &can, MOTION_CAN_CTRL_ENABLE, 0U, order++, 770U) == true);
    CHECK(send_rpdo(&st, &guard, &can, 3U, MOTION_CAN_STEPPER_MODE_HOLD, 0U, 0U, 0U, order++, 810U) == true);
    CHECK(st.t_rpdo_ms == 810U);
    /* 重复滚码 seq=3 必须拒绝 */
    CHECK(send_rpdo(&st, &guard, &can, 3U, MOTION_CAN_STEPPER_MODE_HOLD, 0U, 0U, 0U, order++, 820U) == false);
    /* 越界目标 > 24000 (240.00 mm) 必须拒绝 */
    CHECK(send_rpdo(&st, &guard, &can, 4U, MOTION_CAN_STEPPER_MODE_ABS, 0U, 24001U, 1000U, order++, 825U) == false);
}

/* 组 4：第 5 层展开跨 65535<->0 抖动、448.0 ms 严格截止、冻结双轨独立与精确秩右删失分位数 */
static void test_layer5_unwrapped_settle_and_exact_rank_quantile(void)
{
    StepperStandstillWin_t track1;
    StepperDiagFreezeBuf_t diag;
    StepperSettleSample_t sample;
    uint32_t i;

    /* 1. 跨 65535 <-> 0 静止抖动：展开为 0 -> +1 -> 0，相邻差 1、峰峰值 1，严禁误判运动 */
    StepperStandstill_Reset(&track1);
    for (i = 0U; i < STEPPER_STANDSTILL_SAMPLES; ++i)
    {
        uint16_t raw = ((i % 2U) == 0U) ? 65535U : 0U;
        StepperStandstill_Push1ms(&track1, raw, 100U + i);
    }
    CHECK(StepperStandstill_IsQuiet(&track1) == true);

    /* 2. 轨 2 448.0 ms 前末窗达标（447.2 ms -> OBSERVED）且冻结后不影响轨 1 */
    StepperDiag_Init(&diag);
    for (i = 0U; i < 63U; ++i)
    {
        StepperDiag_Push1ms(&diag, (uint16_t)(65500U + i * 5U), i, i * 1000U);
    }
    CHECK(StepperDiag_Trigger(&diag, 63000U));
    /* 后触发前 427 样持续运动（每拍 +4 count），k=427..447 共 21 样在 65535<->0 静止抖动 */
    for (i = 0U; i < STEPPER_DIAG_POST_SAMPLES; ++i)
    {
        uint16_t raw = (i < 427U) ? (uint16_t)(i * 4U) : (((i % 2U) == 0U) ? 65535U : 0U);
        uint32_t ts_us = 63000U + 200U + (i * 1000U); /* phi = 200 us */
        StepperDiag_Push1ms(&diag, raw, 63U + i, ts_us);
    }
    CHECK(diag.state == STEPPER_DIAG_FROZEN);
    StepperDiag_EvalSettle(&diag, &sample);
    CHECK(sample.status == STEPPER_SETTLE_OBSERVED);
    CHECK(sample.t_settle_us == 447200U);
    CHECK(sample.t_quiet_start_us == 427200U);

    /* 冻结期间继续推送不影响轨 2 缓存，同时轨 1 仍实时响应新运动 */
    StepperDiag_Push1ms(&diag, 12345U, 999U, 999000U);
    StepperDiag_EvalSettle(&diag, &sample);
    CHECK(sample.status == STEPPER_SETTLE_OBSERVED);
    CHECK(sample.t_settle_us == 447200U);
    StepperStandstill_Push1ms(&track1, 100U, 100U + STEPPER_STANDSTILL_SAMPLES);
    CHECK(StepperStandstill_IsQuiet(&track1) == false);

    /* 3. 反例：末窗在 448.8 ms > 448.0 ms 才达标 -> 必须严格归右删失 */
    StepperDiag_Init(&diag);
    CHECK(StepperDiag_Trigger(&diag, 10000U));
    for (i = 0U; i < STEPPER_DIAG_POST_SAMPLES; ++i)
    {
        uint16_t raw = (i < 428U) ? (uint16_t)(i * 5U) : 4000U;
        uint32_t ts_us = 10000U + 800U + (i * 1000U); /* k=448 时刻 = 448.8 ms */
        StepperDiag_Push1ms(&diag, raw, i, ts_us);
    }
    StepperDiag_EvalSettle(&diag, &sample);
    CHECK(sample.status == STEPPER_SETTLE_RIGHT_CENSORED);
    CHECK(sample.late_window_us == 448800U);

    /* 4. 丢样 -> 无效样本（不入分布） */
    StepperDiag_Init(&diag);
    CHECK(StepperDiag_Trigger(&diag, 20000U));
    for (i = 0U; i < STEPPER_DIAG_POST_SAMPLES; ++i)
    {
        uint32_t now_ms = (i >= 10U) ? (i + 2U) : i; /* i=10 注入 dt=3 ms 丢样 */
        StepperDiag_Push1ms(&diag, 1000U, now_ms, 20000U + 500U + (i * 1000U));
    }
    StepperDiag_EvalSettle(&diag, &sample);
    CHECK(sample.status == STEPPER_SETTLE_INVALID);

    /* 5. 精确排序秩右删失分位数：5% vs 8% 右删失下的 P95 边界裁定 */
    {
        StepperSettleSample_t batch[105];
        uint32_t scratch[105];
        StepperQuantileResult_t qr;

        /* 5a. N_valid=0（全无效）-> NO_VALID */
        memset(batch, 0, sizeof(batch));
        StepperDiag_ComputeQuantile(batch, 5U, 950U, scratch, 105U, &qr);
        CHECK(qr.status == STEPPER_QUANTILE_NO_VALID);
        CHECK(qr.n_invalid == 5U);

        /* 5b. 100 有效（95 未删失 + 5 右删失）+ 2 无效：P95 秩 r_95 = 95 <= 95 -> 精确值 */
        memset(batch, 0, sizeof(batch));
        for (i = 0U; i < 95U; ++i)
        {
            batch[i].status = STEPPER_SETTLE_OBSERVED;
            batch[i].t_settle_us = (95U - i) * 1000U; /* 故意倒序，验证内部排序 */
        }
        for (i = 95U; i < 100U; ++i)
        {
            batch[i].status = STEPPER_SETTLE_RIGHT_CENSORED;
        }
        batch[100].status = STEPPER_SETTLE_INVALID;
        batch[101].status = STEPPER_SETTLE_INVALID;

        StepperDiag_ComputeQuantile(batch, 102U, 950U, scratch, 105U, &qr);
        CHECK(qr.status == STEPPER_QUANTILE_EXACT);
        CHECK(qr.n_valid == 100U);
        CHECK(qr.n_obs == 95U);
        CHECK(qr.n_cens == 5U);
        CHECK(qr.n_invalid == 2U);
        CHECK(qr.rank_q == 95U);
        CHECK(qr.value_us == 95000U);

        /* 5c. 100 有效（92 未删失 + 8 右删失）：P95 秩 r_95 = 95 > 92 -> 禁报点估计，报 >448.0 ms */
        for (i = 92U; i < 100U; ++i)
        {
            batch[i].status = STEPPER_SETTLE_RIGHT_CENSORED;
        }
        StepperDiag_ComputeQuantile(batch, 100U, 950U, scratch, 105U, &qr);
        CHECK(qr.status == STEPPER_QUANTILE_CENSORED_GT_TOBS);
        CHECK(qr.rank_q == 95U);
        CHECK(qr.n_obs == 92U);
        CHECK(qr.value_us == STEPPER_DIAG_T_OBS_US);
    }
}

int main(void)
{
    test_disable_baseline_locked_and_fresh_standstill_gate();
    test_watchdogs_same_tick_priority_and_qstop_intervals();
    test_reanchor_config_b_and_per_fault_reset();
    test_layer5_unwrapped_settle_and_exact_rank_quantile();
    printf("[PASS] test_slave_stepper (4 groups)\n");
    return 0;
}
