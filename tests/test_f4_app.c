#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "hub_master.h"
#include "bsp_stepper_hw.c"
static bool inject_reset;
static bool raced_reset(uint32_t gen)
{
    if (inject_reset) { StepperHw_Trip(BSP_SAFETY_EVT_SAFE_DISABLE, 0U); }
    return StepperHw_Reset(gen);
}
#define StepperHw_Reset raced_reset
#include "slave_app.c"
#undef StepperHw_Reset

/* 保留应用、寄存器写序、快照和真实协议栈，模拟时间、总线与机械反馈。 */
static CanF4Rx_t queue[8];
static uint32_t order, queued, read_at, fence;
static uint8_t feedback_data[8];
static unsigned bytes_out;
static int uart_command = -1;
int UartF4_Read(void) { int c = uart_command; uart_command = -1; return c; }
bool UartF4_Write(uint8_t byte) { (void)byte; ++bytes_out; return true; }
bool CanF4_Start(void) { return true; }
bool CanF4_BusOff(void) { return false; }
uint32_t CanF4_Fence(void) { return fence; }
void CanF4_Poll(CanF4Core_t *core, uint32_t now) { (void)core; (void)now; }
bool CanF4_Send(CanF4Core_t *core, const uint8_t *pdo)
{
    (void)core;
    if (pdo) { memcpy(feedback_data, pdo, 8); }
    return pdo != NULL;
}
bool CanF4_Pop(CanF4Rx_t *f)
{
    if (read_at == queued) { return false; }
    *f = queue[read_at++ & 7U];
    return true;
}
static CanF4Rx_t *frame(uint16_t id)
{
    CanF4Rx_t *f = &queue[queued++ & 7U];
    *f = (CanF4Rx_t){.id = id, .order = ++order, .ms = clock_ms, .fence = fence};
    return f;
}
static void heartbeat(uint8_t seq)
{
    CanF4Rx_t *f = frame(0x700U);
    MotionCan_HeartbeatFrame_t hb = {MOTION_CAN_STATE_IDLE, seq};
    assert(MotionCan_EncodeHeartbeat(&hb, f->data, &f->dlc) == MOTION_CAN_OK);
}
static void ctrl(MotionCan_CtrlCmd_t cmd)
{
    CanF4Rx_t *f = frame(0x302U);
    MotionCan_CtrlFrame_t c = {.ctrl_cmd = cmd};
    assert(MotionCan_EncodeCtrl(&c, f->data, &f->dlc) == MOTION_CAN_OK);
}
static void advance(unsigned n)
{
    while (n--) {
        ++clock_ms;
        cycles.CYCCNT = 168000U * clock_ms;
        SlaveApp_Run();
        assert(!primask);
    }
}
static void compare(void)
{
    assert(pulse.CR1 & TIM_CR1_CEN);
    pulse.SR = TIM_SR_CC1IF;
    pulse.CNT = 10U;
    cycles.CYCCNT = motor.expected_cc1_cyc;
    StepperHw_Irq();
    assert(!primask && !guard.tim5_overrun_latched);
}
static void apply_ok(const BspStepperHw_Cmd_t *cmd)
{
    bool ok = StepperHw_Apply(1U, cmd);
    assert(ok);
}
static void hardware(void)
{
    StepperHw_EarlyOff();
    bool ok = StepperHw_Init(true);
    assert(ok && guard.safety_inhibit && events);
    ok = StepperHw_Arm(guard.safety_gen, 0, false);
    assert(!ok);
    port_b.IDR = GPIO_PIN_13;
    events = 0U;
    ok = StepperHw_Init(false);
    assert(ok);
    ok = StepperHw_Arm(1U, 0, false);
    assert(ok);
    BspStepperHw_Cmd_t cmd = {true, 0U, 199U, 10U, 100, 10U};
    cycles.CYCCNT = UINT32_MAX - 2200U;
    apply_ok(&cmd);
    uint32_t first = motor.expected_cc1_cyc;
    cmd.arr = 399U;
    apply_ok(&cmd);
    compare();
    assert(motor.expected_cc1_cyc == first + 200U*168U);
    compare();
    assert(motor.expected_cc1_cyc == first + 600U*168U);
    StepperHw_CheckPulse(1U);
    for (unsigned i = 0U; i < 15U; ++i) {
        StepperHw_CheckPulse(1U);
        if (i == 9U) { apply_ok(&cmd); }
    }
    assert(guard.tim5_stall_latched && !(pulse.CR1 & TIM_CR1_CEN) && !motor.en_active);
    ok = StepperHw_Apply(1U, &cmd);
    assert(!ok);
    events = 0U;
    ok = StepperHw_Init(false);
    assert(ok);
    ok = StepperHw_Arm(1U, 0, true);
    assert(ok);
    cmd.max_lease_steps = 1U;
    apply_ok(&cmd);
    compare();
    StepperStop_t stop = StepperHw_Freeze();
    assert(stop.exhausted && !stop.running && stop.step == 1 && clears);
}
static void home_cycle(void)
{
    bool ok = SlaveApp_Init();
    assert(ok);
    advance(25U);
    heartbeat(100U);
    advance(1U);
    heartbeat(1U);
    advance(1U);
    assert(!axis.hb_synced);
    advance(251U);
    heartbeat(101U);
    ctrl(MOTION_CAN_CTRL_HOMING);
    advance(1U);
    assert(!axis.hb_synced && !motor.en_active);
    advance(19U);
    heartbeat(102U);
    ctrl(MOTION_CAN_CTRL_HOMING);
    advance(1U);
    assert(axis.hb_synced && motor.en_active && home.phase == STEPPER_HOME_SEEK1);
    uint8_t hb = 103U;
    for (unsigned i = 0; i < 2400U && !axis.homed; ++i) {
        if (i % 100U == 0U) { heartbeat(hb++); }
        uint32_t next = (clock_ms + 1U) * 168000U;
        while (motor.pwm_running && (int32_t)(next - motor.expected_cc1_cyc) >= 0) { compare(); }
        encoder_timer.CNT = (uint16_t)(-motor.cmd_step * 4096 / 1600);
        port_b.IDR = motor.cmd_step <= -100 ? GPIO_PIN_12 : 0U;
        advance(1U);
        assert(!axis.fault_bitmap);
    }
    assert(axis.homed && !motor.en_active && axis.cmd_step == 0 && encoder.enc_total_cnt == 0);
    assert(axis.disable_baseline_locked && axis.post_disable_recheck_pending);
    ctrl(MOTION_CAN_CTRL_ENABLE);
    advance(1U);
    assert(!motor.en_active);
    advance(29U);
}
static void wire_cycle(void)
{
    HubMaster_t h;
    HubMaster_Init(&h, true);
    h.phase_tick = 3U;
    HubRx_t fb = {.id = 0x182U, .dlc = 8U, .rx_tick_ms = clock_ms};
    memcpy(fb.data, feedback_data, 8U);
    HubInput_t in = {.rx = &fb, .rx_count = 1U, .now_ms = clock_ms,
                     .cmd = {.node = 2U, .kind = HUB_CMD_ENABLE}};
    HubOutput_t out;
    HubMaster_Step5ms(&h, &in, &out);
    assert(out.count == 1U && out.tx[0].id == 0x302U);
    CanF4Rx_t *f = frame(out.tx[0].id);
    f->dlc = out.tx[0].dlc;
    memcpy(f->data, out.tx[0].data, 8U);
    advance(1U);
    assert(motor.en_active && !axis.disable_baseline_locked);
    in.done = (HubCompletion_t){.sent = true, .token = out.tx[0].token, .ms = clock_ms};
    advance(10U);
    fb.rx_tick_ms = in.now_ms = clock_ms;
    memcpy(fb.data, feedback_data, 8U);
    in.cmd.kind = HUB_CMD_NONE;
    HubMaster_Step5ms(&h, &in, &out);
    assert(h.axis[1].active && out.count == 1U && out.tx[0].id == 0x202U);
    in.rx_count = 0U;
    in.cmd = (HubCommand_t){.node = 2U, .kind = HUB_CMD_MOVE, .epoch = h.cmd_epoch, .pos_001mm = 100U, .freq_hz = 1200U};
    HubMaster_Step5ms(&h, &in, &out);
    in.cmd.kind = HUB_CMD_NONE;
    HubMaster_Step5ms(&h, &in, &out);
    assert(out.count == 1U && out.tx[0].id == 0x202U);
    f = frame(out.tx[0].id);
    f->dlc = out.tx[0].dlc;
    memcpy(f->data, out.tx[0].data, 8U);
    advance(10U);
    assert(axis.target_step == 200 && axis.max_freq_hz == 1200U && motor.pwm_running);
    fence = ++order;
    StepperHw_Trip(BSP_SAFETY_EVT_ESTOP_LATCH, 1U);
    StepperHw_Trip(BSP_SAFETY_EVT_SAFE_DISABLE, 0U);
    assert(!motor.en_active && guard.estop_latch_pending && !guard.estop_level_active);
    advance(449U);
    assert(axis.sm.state == MOTION_CAN_STATE_FAULT_LATCHED && diag.state == STEPPER_DIAG_FROZEN);
    assert(diag.pre_count == 63U && diag.post_count == 449U && diag.phi_us <= 1000U);
    uart_command = 'D';
    SlaveApp_Run();
    assert(!bytes_out);
    bus.pending_emcy_mask = 0U;
    ctrl(MOTION_CAN_CTRL_FAULT_RESET);
    advance(1U);
    assert(axis.sm.state == MOTION_CAN_STATE_IDLE);
    uart_command = 'D';
    for (unsigned i = 0; i < 2080U; ++i) { SlaveApp_Run(); }
    assert(bytes_out == 2080U && diag.state == STEPPER_DIAG_ARMED);
}
static void prepare_active(MotionCan_State_t state)
{
    port_b.IDR = exti.PR = 0U;
    events = 0U;
    bool ok = StepperHw_Init(false);
    assert(ok);
    generation = 1U;
    ok = StepperHw_Arm(generation, 0, state == MOTION_CAN_STATE_HOMING);
    assert(ok);
    SlaveStepper_Init(&axis, false);
    CanF4Core_Init(&bus);
    StepperMotion_EncInit(&encoder, 0U);
    axis.pb2_en = axis.can_session_active = axis.hb_synced = true;
    axis.homed = state == MOTION_CAN_STATE_OP_ENABLED;
    axis.sm.state = state;
    axis.post_disable_recheck_pending = axis.disable_baseline_locked = false;
    axis.t_sess_ms = axis.t_rpdo_ms = clock_ms;
    order = fence = 0U;
    home = (Home_t){.phase = STEPPER_HOME_SEEK1, .generation = 1U, .start_ms = clock_ms};
    encoder_timer.CNT = 0U;
}

static void safety_interleavings(void)
{
    prepare_active(MOTION_CAN_STATE_HOMING);
    apply(STEPPER_DIR_REV, 2500U, -1000, 30U);
    ctrl(MOTION_CAN_CTRL_QUICK_STOP);
    advance(1U);
    assert(axis.sm.state == MOTION_CAN_STATE_QUICK_STOP && !home_active);
    exti.PR = GPIO_PIN_12;
    StepperHw_Exti();
    assert(!motor.en_active && guard.safety_inhibit);
    safety_events();
    assert(axis.sm.state == MOTION_CAN_STATE_FAULT_LATCHED);

    prepare_active(MOTION_CAN_STATE_OP_ENABLED);
    axis.cmd_step = 1000;
    motor.cmd_step = 1004;
    encoder.enc_total_cnt = -2509;
    encoder.last_raw16 = (uint16_t)-2509;
    encoder_timer.CNT = (uint16_t)-2509;
    StepperHw_Trip(BSP_SAFETY_EVT_SAFE_DISABLE, 0U);
    safety_events();
    assert(axis.cmd_step == 1004 && axis.disable_actual_step == 980);
    advance(21U);
    assert(!axis.homed && !axis.fault_bitmap);

    prepare_active(MOTION_CAN_STATE_HOMING);
    home.settling = true;
    home_sample(600, 600U);
    assert(axis.fault_bitmap & SLAVE_FAULT_BIT_ENCODER);
    prepare_active(MOTION_CAN_STATE_HOMING);
    apply(STEPPER_DIR_REV, 2500U, -1000, 30U);
    high_ms = 3U;
    pulse.SR = TIM_SR_CC1IF;
    pulse.CNT = 12U;
    cycles.CYCCNT = motor.expected_cc1_cyc + 400U * 168U;
    home_sample(0, 0U);
    assert(!motor.en_active && (axis.fault_bitmap & SLAVE_FAULT_BIT_TIM5));

    prepare_active(MOTION_CAN_STATE_OP_ENABLED);
    motor.cmd_step = axis.cmd_step = axis.actual_step = axis.target_step = 48000;
    axis.cur_freq_hz = 500U;
    move_control();
    assert(!axis.cur_freq_hz);
    axis.target_step = 46000;
    move_control();
    assert(motor.pwm_running && motor.active_dir == STEPPER_DIR_REV);

    prepare_active(MOTION_CAN_STATE_OP_ENABLED);
    fault(SLAVE_FAULT_BIT_BUS_OFF, MOTION_CAN_FAULT_CAN_BUS_OFF, 0U);
    advance(202U);
    bus.pending_emcy_mask = 0U;
    bus.bo_state = CAN_F4_BO_RECOVERED;
    inject_reset = true;
    ctrl(MOTION_CAN_CTRL_FAULT_RESET);
    advance(1U);
    assert(bus.bo_state == CAN_F4_BO_RECOVERED && axis.fault_bitmap);
    inject_reset = false;
    advance(202U);
    ctrl(MOTION_CAN_CTRL_FAULT_RESET);
    advance(1U);
    assert(!axis.fault_bitmap && bus.bo_state == CAN_F4_BO_NONE);

    prepare_active(MOTION_CAN_STATE_OP_ENABLED);
    axis.min_allowed_order = axis.rpdo_allowed_order = fence = order = UINT32_MAX - 1U;
    for (unsigned i = 0; i < 3U; i++) {
        CanF4Rx_t *f = frame(0x202U);
        MotionCan_StepperCmdFrame_t hold = {.seq = (uint8_t)i, .mode = MOTION_CAN_STEPPER_MODE_HOLD};
        assert(MotionCan_EncodeStepperCmd(&hold, f->data, &f->dlc) == MOTION_CAN_OK);
        advance(1U);
        assert(axis.t_rpdo_ms == clock_ms - 1U && axis.t_sess_ms == axis.t_rpdo_ms);
    }
    advance(50U);
    assert(axis.sm.state == MOTION_CAN_STATE_QUICK_STOP);
    advance(250U);
    assert(axis.fault_bitmap & SLAVE_FAULT_BIT_CAN_WDG);
}

static void stop_and_release(void)
{
    prepare_active(MOTION_CAN_STATE_OP_ENABLED);
    axis.cmd_step = motor.cmd_step = 1000;
    encoder.enc_total_cnt = -2509;
    encoder.last_raw16 = (uint16_t)-2509;
    encoder_timer.CNT = (uint16_t)-2509;
    apply(STEPPER_DIR_FWD, 1000U, 1500, 16U);
    pulse.CNT = 12U;
    pulse.SR = TIM_SR_CC1IF;
    cycles.CYCCNT = motor.expected_cc1_cyc + 336U;
    StepperSample_t s = {.cmd_step = 1000};
    ctrl(MOTION_CAN_CTRL_DISABLE);
    CanF4Rx_t f;
    bool ok = CanF4_Pop(&f);
    assert(ok);
    receive(&f, &s, -2509);
    assert(axis.cmd_step == 1001 && axis.disable_actual_step == 980);
    advance(21U);
    assert(!axis.homed && !axis.fault_bitmap && !axis.post_disable_recheck_pending);
    const int errors[] = {-41, -40, 0, 40, 41, 50, -200, -600};
    for (int steps = 400; steps <= 800; steps += 400) {
      for (unsigned j = 0; j < sizeof(errors)/sizeof(errors[0]); ++j) {
        int err = errors[j];
        if (steps + err < 0) { continue; }
        prepare_active(MOTION_CAN_STATE_HOMING);
        motor.cmd_step = -100;
        apply(STEPPER_DIR_REV, 2500U, -1000, 30U);
        pulse.SR = TIM_SR_CC1IF;
        pulse.CNT = 10U;
        cycles.CYCCNT = motor.expected_cc1_cyc;
        high_ms = 3U;
        home_sample(0, 0U);
        assert(motor.cmd_step == -101 && home.start_step == -101 && home.phase == STEPPER_HOME_RELEASE_VERIFY);
        low_ms = 0U;
        for (int i = 0; i < steps; ++i) {
            if (!(i % 10)) { home_control(); }
            compare();
            axis.cmd_step = motor.cmd_step;
            if (i == 398 && steps == 400) {
                low_ms = 11U;
                home_sample(-1021, (uint16_t)-1021);
                assert(home.phase == STEPPER_HOME_RELEASE_VERIFY && !axis.fault_bitmap);
            }
        }
        low_ms = 11U;
        int32_t cnt = -((steps + err) * 4096 + 800) / 1600;
        encoder_timer.CNT = (uint16_t)cnt;
        home_sample(cnt, (uint16_t)cnt);
        if (magnitude(err) > 40) { assert(axis.fault_bitmap & SLAVE_FAULT_BIT_ENCODER); }
        else { assert(home.phase == STEPPER_HOME_SEEK2_SETTLE && !axis.fault_bitmap && home.start_step == steps - 101); }
      }
    }
    for (unsigned pre = 0; pre < 2U; ++pre) {
        prepare_active(MOTION_CAN_STATE_HOMING);
        home.phase = pre ? STEPPER_HOME_PRE_BACKOFF : STEPPER_HOME_RELEASE_VERIFY;
        for (int i = 0; i < 400; ++i) {
            if (!(i % 10)) { home_control(); }
            compare();
            axis.cmd_step = motor.cmd_step;
        }
        low_ms = 11U;
        encoder_timer.CNT = (uint16_t)-922;
        pulse.SR = TIM_SR_CC1IF;
        pulse.CNT = 10U;
        home_sample(-922, (uint16_t)-922);
        assert(home.release_stopping && motor.lease_steps == 1U);
        home_control();
        assert(motor.lease_steps == 1U);
        compare();
        home_sample(-922, (uint16_t)-922);
        assert(axis.cmd_step == 401 && (axis.fault_bitmap & SLAVE_FAULT_BIT_ENCODER));
    }
}

static void reset_sample_gate(void)
{
    prepare_active(MOTION_CAN_STATE_OP_ENABLED);
    fault(SLAVE_FAULT_BIT_ENCODER, MOTION_CAN_FAULT_ENCODER_ERR, 0U);
    advance(205U);
    bus.pending_emcy_mask = 0U;
    assert(StepperStandstill_IsQuiet(&axis.standstill));
    ++clock_ms; /* 模拟一次漏采 */
    ctrl(MOTION_CAN_CTRL_FAULT_RESET);
    encoder_timer.CNT = 3U;
    advance(1U);
    assert(axis.fault_bitmap && axis.standstill.valid_samples == 1U);
    advance(20U);
    ctrl(MOTION_CAN_CTRL_FAULT_RESET);
    advance(1U);
    assert(axis.sm.state == MOTION_CAN_STATE_IDLE);
}

static void arrival_edges(void)
{
    for (unsigned late = 0U; late <= 1U; ++late) {
        prepare_active(MOTION_CAN_STATE_OP_ENABLED);
        axis.t_rpdo_ms = clock_ms - 50U;
        CanF4Rx_t *f = frame(0x202U);
        MotionCan_StepperCmdFrame_t hold = {.mode = MOTION_CAN_STEPPER_MODE_HOLD};
        assert(MotionCan_EncodeStepperCmd(&hold, f->data, &f->dlc) == MOTION_CAN_OK);
        f->ms += late;
        advance(1U);
        assert(axis.sm.state == (late ? MOTION_CAN_STATE_QUICK_STOP : MOTION_CAN_STATE_OP_ENABLED));
        prepare_active(MOTION_CAN_STATE_OP_ENABLED);
        axis.t_sess_ms = clock_ms - 300U;
        heartbeat(1U);
        queue[(queued-1U) & 7U].ms += late;
        advance(1U);
        assert(!!(axis.fault_bitmap & SLAVE_FAULT_BIT_CAN_WDG) == !!late);
    }
    prepare_active(MOTION_CAN_STATE_OP_ENABLED);
    consumed_fence = fence = 1U;
    order = axis.min_allowed_order = 0x80000002U;
    heartbeat(1U);
    advance(1U);
    assert(axis.last_hb_seq == 1U && axis.min_allowed_order == 0x80000003U);
}

/* 每个整数速度在边界前一拍走真实输出、旧周期在途、比较中断和下一拍裁决。 */
static void pulse_sweep(void)
{
    const int lag[] = {3, 5, 20};
    for (uint8_t dir = 0; dir < 2U; ++dir) {
        int sign = dir ? -1 : 1;
        int end = dir ? 0 : STEPPER_STROKE_MAX_STEPS;
        for (uint16_t v = 501; v <= 5000; ++v) {
            int d = StepperMotion_ComputeDqstop(v) + 1;
            int start = end - sign * d;
            uint16_t hz = v > 700U ? (uint16_t)(v - 200U) : 500U;
            uint16_t period = (uint16_t)((1000000U + hz - 1U) / hz);
            unsigned nominal = (hz + 99U) / 100U;
            for (unsigned l = 0; l < 3U; ++l) {
                for (unsigned phase = 0; phase <= nominal; ++phase) {
                    prepare_active(MOTION_CAN_STATE_OP_ENABLED);
                    axis.cmd_step = motor.cmd_step = start;
                    axis.actual_step = start - sign * lag[l];
                    axis.target_step = end;
                    axis.max_freq_hz = 5000U;
                    apply(dir, v, end, 10U);
                    uint16_t old = (uint16_t)((1000000U + v - 1U)/v);
                    assert(motor.active_period_us == old);
                    move_control();
                    assert(!axis.fault_bitmap && axis.cur_freq_hz == hz && motor.active_dir == dir);
                    unsigned lease = motor.lease_steps;
                    assert(lease == nominal && requested_us == period);
                    for (unsigned i = 0; i < lease; ++i) {
                        uint32_t expected = motor.expected_cc1_cyc;
                        uint16_t active = i ? period : old;
                        assert(motor.active_period_us == active);
                        compare();
                        assert(motor.lease_steps == lease-i-1U && motor.cmd_step == start + sign*(int)(i+1U));
                        if (motor.lease_steps) { assert(motor.expected_cc1_cyc == expected + active*168U); }
                        axis.cmd_step = motor.cmd_step;
                        axis.actual_step = motor.cmd_step - sign * (i+1U < phase ? lag[l] : 0);
                        assert(remaining(axis.actual_step, dir) >= remaining(axis.cmd_step, dir));
                    }
                    assert(!motor.pwm_running && motor.normal_lease_exhausted);
                    move_control();
                    assert(!axis.fault_bitmap && axis.cur_freq_hz >= hz-200 && axis.cur_freq_hz <= hz+40);
                    assert(motor.lease_steps <= (axis.cur_freq_hz+99U)/100U);
                }
            }
        }
    }
    puts("[PASS] hardware lease and compare sweep, loaded periods and next decision");
}

static void capture_jitter(void)
{
    for (unsigned extra = 0U; extra <= 10U; extra += 5U) {
        StepperDiag_Init(&diag);
        StepperSample_t s = {.trigger_count = trigger_seen};
        for (unsigned i = 0; i < 63U; ++i) { ++last_ms; capture(&s, 1U); }
        ++s.trigger_count;
        s.trigger_cycle = UINT32_MAX - 1000U;
        for (unsigned k = 0; k <= 448U; ++k) {
            s.raw16 = (uint16_t)(k < 427U ? 3U*k : 1281U);
            s.cycle = s.trigger_cycle + (995U + 1000U*k + (k == 447U ? extra : 0U))*168U;
            ++last_ms;
            capture(&s, 1U);
        }
        assert(diag_header[7] == (447995U + extra)*168U);
        assert(diag_header[6] == (extra <= 5U ? STEPPER_SETTLE_OBSERVED : STEPPER_SETTLE_RIGHT_CENSORED));
    }
}

int main(void)
{
    hardware();
    home_cycle();
    wire_cycle();
    safety_interleavings();
    stop_and_release();
    arrival_edges();
    reset_sample_gate();
    pulse_sweep();
    capture_jitter();
    assert(clock_ms == feeds + 1U);
    puts("[PASS] register model, homing, reanchor, command wire roundtrip and frozen capture");
    return 0;
}
