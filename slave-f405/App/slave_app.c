#include "slave_app.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "bsp_can_f4.h"
#include "bsp_can_f4_core.h"
#include "bsp_safety_f4_core.h"
#include "bsp_stepper_hw.h"
#include "bsp_uart_f4.h"
#include "motion_can_proto.h"
#include "slave_stepper.h"
#include "stepper_cfg.h"
#include "stepper_motion.h"

#define EVENT_BIT(e) (1UL << (e))

typedef struct {
    StepperHomePhase_t phase;
    uint32_t start_ms, settle_ms, generation;
    int32_t start_step, total_steps, last_motion_step, stop_step;
    int64_t start_cnt, touch_cnt;
    bool settling, release_stopping;
} Home_t;

static SlaveStepper_t axis;
static CanF4Core_t bus;
static StepperEncMonitor_t encoder;
static StepperDiagFreezeBuf_t diag;
static Home_t home;
static uint32_t last_ms, control_ms, generation, trigger_seen;
static uint32_t diag_header[8], export_byte, consumed_fence;
static int32_t previous_step, control_step;
static uint16_t high_ms, low_ms, expected_steps;
static uint8_t miss_ticks;
static bool tracking, origin;

static int32_t magnitude(int32_t n) { return n < 0 ? -n : n; }
static int32_t smaller(int32_t a, int32_t b) { return a < b ? a : b; }
static int32_t remaining(int32_t pos, uint8_t dir)
{
    int32_t d = dir == STEPPER_DIR_FWD ? STEPPER_STROKE_MAX_STEPS - pos : pos;
    return d > 0 ? d : 0;
}

static void fault(uint32_t bit, MotionCan_FaultCode_t code, uint16_t aux)
{
    StepperHw_Off();
    SlaveStepper_OnFault(&axis, NULL, &bus, bit, code, aux, true, last_ms);
}

static void safety_events(void)
{
    BspSafetyGuard_t snapshot;
    StepperSample_t off;
    bool valid;
    uint32_t bits = StepperHw_TakeEvents(&snapshot, &off, &valid);
    if (valid && axis.pb2_en && !axis.disable_baseline_locked) {
        axis.cmd_step = off.cmd_step;
        axis.actual_step = StepperMotion_EncCountsToSteps(encoder.enc_total_cnt + (int16_t)(off.raw16 - encoder.last_raw16));
    }
    generation = snapshot.safety_gen;
    if (!bits) { return; }
    uint32_t fence = CanF4_Fence();
    uint8_t data[2] = {MOTION_CAN_ESTOP_LATCH, snapshot.last_estop_src};
    if (bits & EVENT_BIT(BSP_SAFETY_EVT_ESTOP_LATCH)) {
        (void)SlaveStepper_OnEstopFrame(&axis, NULL, &bus, data, 2U, fence, last_ms);
    }
    if ((bits & EVENT_BIT(BSP_SAFETY_EVT_SAFE_DISABLE)) && !snapshot.estop_level_active) {
        data[0] = MOTION_CAN_ESTOP_SAFE_DISABLE;
        (void)SlaveStepper_OnEstopFrame(&axis, NULL, &bus, data, 2U, fence, last_ms);
    }
    if (bits & EVENT_BIT(BSP_SAFETY_EVT_BUS_OFF)) {
        fault(SLAVE_FAULT_BIT_BUS_OFF, MOTION_CAN_FAULT_CAN_BUS_OFF, 0U);
    }
    if (bits & EVENT_BIT(BSP_SAFETY_EVT_RX_OVERFLOW)) {
        fault(SLAVE_FAULT_BIT_CAN_RF0L, MOTION_CAN_FAULT_INTERNAL, STEPPER_AUX_CAN_RF0L);
    }
    if (bits & (EVENT_BIT(BSP_SAFETY_EVT_HARD_LIMIT) | EVENT_BIT(BSP_SAFETY_EVT_ILLEGAL_ORIGIN))) {
        axis.pb13_high_ms = 0U;
        fault(SLAVE_FAULT_BIT_HARD_LIMIT, MOTION_CAN_FAULT_HARD_LIMIT, 0U);
    }
    if (bits & (EVENT_BIT(BSP_SAFETY_EVT_TIM5_OVERRUN) | EVENT_BIT(BSP_SAFETY_EVT_TIM5_STALL) |
                EVENT_BIT(BSP_SAFETY_EVT_TIM5_MISS))) {
        fault(SLAVE_FAULT_BIT_TIM5, MOTION_CAN_FAULT_INTERNAL, STEPPER_AUX_TIM5_FAULT);
    }
}

static void evaluate_capture(uint32_t cycles)
{
    if (diag_header[6] || diag.post_count < STEPPER_STANDSTILL_SAMPLES) { return; }
    const int32_t *p = diag.samples + STEPPER_DIAG_PRE_SAMPLES + diag.post_count - STEPPER_STANDSTILL_SAMPLES;
    int32_t low = p[0], high = p[0];
    for (unsigned i = 1U; i < STEPPER_STANDSTILL_SAMPLES; ++i) {
        if (magnitude(p[i] - p[i-1U]) > STEPPER_STANDSTILL_ADJ_CNT) { return; }
        if (p[i] < low) { low = p[i]; }
        if (p[i] > high) { high = p[i]; }
        if (high - low > STEPPER_STANDSTILL_P2P_CNT) { return; }
    }
    diag_header[6] = cycles <= STEPPER_DIAG_T_OBS_US * BSP_SAFETY_CYC_PER_US ?
                     STEPPER_SETTLE_OBSERVED : STEPPER_SETTLE_RIGHT_CENSORED;
    diag_header[7] = cycles;
}

static void capture(const StepperSample_t *s, uint32_t elapsed)
{
    if (diag.state == STEPPER_DIAG_ARMED && elapsed > 1U) { StepperDiag_Init(&diag); }
    if (trigger_seen != s->trigger_count) {
        trigger_seen = s->trigger_count;
        if (StepperDiag_Trigger(&diag, 0U)) {
            /* 仅对模减后的间隔换算微秒，导出另存原始周期锚点。 */
            diag_header[1] = s->trigger_cycle;
            diag_header[6] = diag_header[7] = 0U;
            if (diag.pre_count < STEPPER_DIAG_PRE_SAMPLES) { diag.buf_overflow = true; }
        }
    }
    uint32_t us = (s->cycle - diag_header[1] + 167U) / BSP_SAFETY_CYC_PER_US;
    if (diag.state == STEPPER_DIAG_CAPTURING && !diag.phi_latched && (us == 0U || us > 1000U)) {
        diag.sample_drop_cnt++;
    }
    bool capturing = diag.state == STEPPER_DIAG_CAPTURING;
    StepperDiag_Push1ms(&diag, s->raw16, last_ms, us);
    if (capturing) {
        evaluate_capture(s->cycle - diag_header[1]);
        if (diag.state == STEPPER_DIAG_FROZEN) {
            if (!diag_header[6]) { diag_header[6] = STEPPER_SETTLE_RIGHT_CENSORED; }
            if (diag.buf_overflow || diag.sample_drop_cnt) { diag_header[6] = STEPPER_SETTLE_INVALID; }
        }
    }
}

/* IDLE 发 D。小端八字：标识、触发周期、首样 us、丢样、无效、样本数、判定、首个达标窗末样相对周期（0 未达标），后接展开序列。 */
static void export_idle(void)
{
    int command = UartF4_Read();
    if (axis.sm.state != MOTION_CAN_STATE_IDLE || diag.state != STEPPER_DIAG_FROZEN) {
        export_byte = 0U;
        return;
    }
    if (command == 'D') {
        diag_header[0] = 0x47414944U;
        diag_header[2] = diag.phi_us;
        diag_header[3] = diag.sample_drop_cnt;
        diag_header[4] = diag.buf_overflow;
        diag_header[5] = STEPPER_DIAG_TOTAL_SAMPLES;
        export_byte = 1U;
    }
    if (export_byte) {
        uint32_t index = export_byte - 1U;
        uint8_t byte = index < sizeof(diag_header) ? ((const uint8_t *)diag_header)[index] :
                       ((const uint8_t *)diag.samples)[index - sizeof(diag_header)];
        if (UartF4_Write(byte) && export_byte++ == sizeof(diag_header) + sizeof(diag.samples)) {
            export_byte = 0U;
            StepperDiag_Init(&diag);
        }
    }
}

static void enter_phase(StepperHomePhase_t phase, int64_t cnt)
{
    home.total_steps += magnitude(axis.cmd_step - home.start_step);
    home.phase = phase;
    home.release_stopping = false;
    home.start_step = home.last_motion_step = axis.cmd_step;
    home.start_cnt = cnt;
    home.generation = generation;
    axis.cur_freq_hz = 0U;
    expected_steps = 0U;
    StepperMotion_EncResetMotionTrackers(&encoder);
}

static void finish_off(SlaveStepper_t *st)
{
    StepperSample_t off = StepperHw_Disable();
    st->cmd_step = off.cmd_step;
    st->disable_actual_step = StepperMotion_EncCountsToSteps(encoder.enc_total_cnt + (int16_t)(off.raw16 - encoder.last_raw16));
    st->last_stop_ms = last_ms;
    StepperStandstill_Reset(&st->standstill);
}

static void receive(const CanF4Rx_t *f, const StepperSample_t *s, int64_t cnt)
{
    if (CanF4_BusOff() || f->fence != CanF4_Fence() || (uint32_t)(last_ms - f->ms) > 1U) { return; }
    /* 对候选状态解码；真实安全屏障只在最终硬件提交时解锁。 */
    SlaveStepper_t next = axis;
    uint32_t mask = StepperHw_Lock();
    BspSafetyGuard_t check = *StepperHw_LockedGuard();
    StepperHw_Unlock(mask);
    if (check.safety_gen != generation) { return; }
    if (f->id == MOTION_CAN_ID_CTRL_STEPPER && f->data[0] == MOTION_CAN_CTRL_FAULT_RESET) {
        if ((axis.fault_bitmap & SLAVE_FAULT_BIT_HARD_LIMIT) && (s->origin || StepperHw_Sample().origin)) { return; }
        /* 即便按上一拍到达时间刷新会话，复位也必须看本拍最新样本和丢样状态。 */
        StepperStandstill_Push1ms(&next.standstill, s->raw16, last_ms);
    }
    if (f->id == MOTION_CAN_ID_HEARTBEAT && axis.can_session_active && !axis.hb_synced) {
        MotionCan_HeartbeatFrame_t hb;
        if (MotionCan_DecodeHeartbeat(f->data, f->dlc, &hb) != MOTION_CAN_OK) { return; }
        /* 失同步后不能从旧序号的正向窗口绕过双帧重锚。 */
        next.last_hb_seq = hb.seq;
    }
    /* 硬件 FIFO 单生产者有序，安全事件清队并改代次。通过门禁后逐帧重基准，
       避免纯逻辑内无符号比较跨过顺序戳回绕点。 */
    if ((int32_t)(f->order - axis.min_allowed_order) < 0 ||
        (f->id == MOTION_CAN_ID_RPDO1_STEPPER && axis.pb2_en &&
         axis.sm.state == MOTION_CAN_STATE_OP_ENABLED && (int32_t)(f->order - axis.rpdo_allowed_order) < 0)) { return; }
    next.min_allowed_order = f->order;
    if (axis.sm.state == MOTION_CAN_STATE_OP_ENABLED) { next.rpdo_allowed_order = f->order; }
    CanF4Core_t candidate = bus;
    bool accepted = SlaveStepper_OnCanRx(&next, &check, &candidate, f->id, f->data, f->dlc, f->order, f->ms);
    if (!accepted) {
        if (f->id == MOTION_CAN_ID_HEARTBEAT) {
            axis.hb_synced = next.hb_synced;
            axis.hb_reanchor_pending = next.hb_reanchor_pending;
            axis.hb_reanchor_ms = next.hb_reanchor_ms;
            axis.hb_reanchor_seq = next.hb_reanchor_seq;
        }
        return;
    }
    if (axis.fault_bitmap && !next.fault_bitmap) {
        if (!StepperHw_Reset(generation)) { return; }
        bus = candidate;
    }
    if (axis.sm.state == MOTION_CAN_STATE_HOMING && next.sm.state == MOTION_CAN_STATE_QUICK_STOP) {
        StepperHw_EndHome();
    }
    if (!axis.pb2_en && next.pb2_en) {
        bool homing = next.sm.state == MOTION_CAN_STATE_HOMING;
        if (CanF4_BusOff() || !StepperHw_Arm(generation, next.cmd_step, homing)) { return; }
        control_step = previous_step = next.cmd_step;
        tracking = false;
        encoder.comp_sat_ms = 0U;
        if (homing) {
            memset(&home, 0, sizeof(home));
            home.start_ms = last_ms;
            home.start_step = axis.cmd_step;
            enter_phase(s->origin ? STEPPER_HOME_PRE_BACKOFF : STEPPER_HOME_SEEK1, cnt);
        }
    } else if (axis.pb2_en && !next.pb2_en) {
        finish_off(&next);
    }
    axis = next;
    if (f->id == MOTION_CAN_ID_RPDO1_STEPPER && axis.sm.state == MOTION_CAN_STATE_OP_ENABLED) {
        MotionCan_StepperCmdFrame_t cmd;
        if (MotionCan_DecodeStepperCmd(f->data, f->dlc, &cmd) == MOTION_CAN_OK) {
            if (cmd.mode == MOTION_CAN_STEPPER_MODE_ABS) { tracking = true; }
            if (cmd.mode == MOTION_CAN_STEPPER_MODE_HOLD) {
                tracking = false;
                StepperHw_Hold();
                expected_steps = 0U;
            }
        }
    }
}

static void home_error(void)
{
    fault(SLAVE_FAULT_BIT_ENCODER, MOTION_CAN_FAULT_ENCODER_ERR, 0U);
}

static void settle(int64_t cnt, uint16_t raw)
{
    if (last_ms - home.settle_ms < STEPPER_HOME_SETTLE_MS || !StepperStandstill_IsQuiet(&axis.standstill)) { return; }
    int32_t n = home.start_step - home.stop_step;
    int32_t travel = -StepperMotion_EncCountsToSteps(cnt - home.start_cnt);
    if (home.last_motion_step - home.stop_step > STEPPER_HOME_TAIL_SILENT_MAX ||
        n < (int32_t)STEPPER_HOME_SEEK2_MIN_STEPS || magnitude(n - travel) > STEPPER_HOME_TOL_MAX_STEPS ||
        cnt - home.touch_cnt > STEPPER_HOME_TOUCH_DIFF_CNT || home.touch_cnt - cnt > STEPPER_HOME_TOUCH_DIFF_CNT || !origin) {
        home_error();
        return;
    }
    uint32_t mask = StepperHw_Lock();
    if (SlaveStepper_TryCommitHomingDone(&axis, StepperHw_LockedGuard(), home.generation, last_ms)) {
        StepperHw_ZeroLocked();
        encoder.last_raw16 = raw;
        StepperMotion_EncResetOrigin(&encoder);
        control_step = previous_step = 0;
    }
    StepperHw_Unlock(mask);
}

static void home_sample(int64_t cnt, uint16_t raw)
{
    int32_t n = magnitude(axis.cmd_step - home.start_step);
    if (last_ms - home.start_ms >= STEPPER_HOME_TIMEOUT_MS ||
        home.total_steps + n > (int32_t)STEPPER_HOME_MAX_TOTAL_STEPS) {
        fault(SLAVE_FAULT_BIT_HOMING_TIMEOUT, MOTION_CAN_FAULT_HOMING_TIMEOUT, 0U);
        return;
    }
    if (home.settling) {
        if (magnitude((int16_t)(raw - encoder.last_raw16)) > STEPPER_IDLE_ENC_JUMP_MAX_CNT) {
            home_error();
            return;
        }
        settle(cnt, raw);
        return;
    }
    if (home.phase == STEPPER_HOME_PRE_BACKOFF || home.phase == STEPPER_HOME_RELEASE_VERIFY) {
        bool pre = home.phase == STEPPER_HOME_PRE_BACKOFF;
        if (low_ms > STEPPER_HOME_DEBOUNCE_CLR_MS && (pre || n >= (int32_t)STEPPER_HOME_REL_MIN_STEPS)) {
            home.release_stopping = true;
            StepperHw_Hold();
            StepperSample_t stopped = StepperHw_Sample();
            if (stopped.running) { return; } /* 等比较中断结清高脉冲，不续租 */
            axis.cmd_step = stopped.cmd_step;
            cnt += (int16_t)(stopped.raw16 - raw);
            n = axis.cmd_step - home.start_step;
            if (n < (pre ? 0 : (int32_t)STEPPER_HOME_REL_MIN_STEPS) ||
                n > (int32_t)(pre ? STEPPER_HOME_PRE_MAX_STEPS : STEPPER_HOME_REL_MAX_STEPS) ||
                home.total_steps + n > (int32_t)STEPPER_HOME_MAX_TOTAL_STEPS ||
                magnitude(n - StepperMotion_EncCountsToSteps(cnt - home.start_cnt)) > StepperMotion_HomingTolSteps(n)) {
                home_error();
                return;
            }
            enter_phase(pre ? STEPPER_HOME_SEEK1 : STEPPER_HOME_SEEK2_SETTLE, cnt);
        } else if (home.release_stopping || n >= (int32_t)(pre ? STEPPER_HOME_PRE_MAX_STEPS : STEPPER_HOME_REL_MAX_STEPS)) { home_error(); }
    } else if (high_ms > STEPPER_HOME_DEBOUNCE_TRIG_MS) {
        StepperStop_t stop = StepperHw_Freeze();
        StepperSeek2StopSnap_t snap = {
            BspSafety_HasAnyTim5Fault(&stop.guard), stop.guard.safety_inhibit, stop.guard.safety_gen,
            home.generation, stop.running, stop.exhausted, stop.pending, stop.count, BSP_SAFETY_TIM5_CCR1_US,
            stop.cycle, stop.expected, ((int32_t)stop.period_us - 20) * (int32_t)BSP_SAFETY_CYC_PER_US, stop.step
        };
        StepperSeek2StopResult_t result;
        StepperMotion_EvalSeek2Stop(&snap, &result);
        if (!result.accepted) {
            if (result.tim5_fault) { fault(SLAVE_FAULT_BIT_TIM5, MOTION_CAN_FAULT_INTERNAL, STEPPER_AUX_TIM5_FAULT); }
            else { home_error(); }
            return;
        }
        if (!StepperHw_SettleStep(home.generation, result.c_stop_cons)) { home_error(); return; }
        axis.cmd_step = result.c_stop_cons;
        if (home.phase == STEPPER_HOME_SEEK1) {
            home.touch_cnt = cnt;
            enter_phase(STEPPER_HOME_RELEASE_VERIFY, cnt);
            return;
        }
        home.stop_step = result.c_stop_cons;
        home.settle_ms = last_ms;
        home.settling = true;
        axis.cur_freq_hz = 0U;
        expected_steps = 0U;
    } else if (home.phase == STEPPER_HOME_SEEK2_SETTLE && n >= (int32_t)STEPPER_HOME_SEEK2_MAX_STEPS) {
        home_error();
    }
}

static void apply(uint8_t dir, uint16_t hz, int32_t stop, uint16_t lease)
{
    axis.cur_dir = dir;
    axis.cur_freq_hz = hz;
    expected_steps = 0U;
    if (!hz) { StepperHw_Hold(); return; }
    uint16_t period = (uint16_t)((1000000U + hz - 1U) / hz);
    BspStepperHw_Cmd_t cmd = {true, dir, (uint16_t)(period - 1U), BSP_SAFETY_TIM5_CCR1_US, stop, lease};
    int32_t rem = dir == STEPPER_DIR_FWD ? stop - axis.cmd_step : axis.cmd_step - stop;
    if (rem > 0) { expected_steps = (uint16_t)smaller(smaller(rem, lease), hz / 100U); }
    if (!StepperHw_Apply(generation, &cmd)) {
        if (StepperHw_Sample().hard_low) { StepperHw_Trip(BSP_SAFETY_EVT_HARD_LIMIT, 0U); }
        else {
            uint32_t mask = StepperHw_Lock();
            bool unchanged = generation == StepperHw_LockedGuard()->safety_gen;
            StepperHw_Unlock(mask);
            if (unchanged) { fault(SLAVE_FAULT_BIT_TIM5, MOTION_CAN_FAULT_INTERNAL, STEPPER_AUX_TIM5_FAULT); }
        }
    }
}

static void home_control(void)
{
    if (home.settling || home.release_stopping) { return; }
    bool back = home.phase == STEPPER_HOME_PRE_BACKOFF || home.phase == STEPPER_HOME_RELEASE_VERIFY;
    uint16_t hz = STEPPER_HOME_BACKOFF_HZ;
    int32_t limit = STEPPER_HOME_MAX_TOTAL_STEPS - home.total_steps;
    if (back) {
        limit = smaller(limit, home.phase == STEPPER_HOME_PRE_BACKOFF ? STEPPER_HOME_PRE_MAX_STEPS : STEPPER_HOME_REL_MAX_STEPS);
    } else if (home.phase == STEPPER_HOME_SEEK2_SETTLE) {
        hz = STEPPER_HOME_SEEK2_HZ;
        limit = smaller(limit, STEPPER_HOME_SEEK2_MAX_STEPS);
    } else {
        hz = axis.cur_freq_hz ? (uint16_t)smaller(axis.cur_freq_hz + STEPPER_ACCEL_HZ_PER_10MS,
                                                  STEPPER_HOME_SEEK1_HZ) : STEPPER_FREQ_MIN_HZ;
    }
    if (magnitude(axis.cmd_step - home.start_step) >= limit) { home_error(); return; }
    apply(back ? STEPPER_DIR_FWD : STEPPER_DIR_REV, hz, home.start_step + (back ? limit : -limit),
          (uint16_t)((hz * 15U + 999U) / 1000U + 2U));
}

static int32_t bound(uint8_t dir, bool closed)
{
    if (!axis.homed) { return axis.cmd_step + (dir == STEPPER_DIR_FWD ? 100 : -100); }
    if (!closed) { return dir == STEPPER_DIR_FWD ? STEPPER_STROKE_MAX_STEPS : 0; }
    int32_t d = remaining(axis.actual_step, dir);
    return dir == STEPPER_DIR_FWD ? smaller(axis.cmd_step + d, STEPPER_PHYS_MAX_STEPS) :
           -smaller(d - axis.cmd_step, -STEPPER_PHYS_MIN_STEPS);
}

static void move_control(void)
{
    bool closed = axis.sm.sub_mode == 0U;
    int32_t delta = axis.target_step - (closed ? axis.actual_step : axis.cmd_step);
    uint8_t desired = delta < 0 ? STEPPER_DIR_REV : STEPPER_DIR_FWD;
    uint8_t dir = axis.cur_freq_hz ? axis.cur_dir : desired;
    StepperSpeedQuery_t q = {axis.homed, closed, dir, desired, axis.cur_freq_hz, axis.max_freq_hz,
        magnitude(delta), remaining(axis.actual_step, dir), remaining(axis.cmd_step, dir),
        magnitude(delta) <= (closed ? STEPPER_DEADBAND_CLOSED_STEPS : STEPPER_DEADBAND_OPEN_STEPS)};
    if (axis.cur_freq_hz > STEPPER_FREQ_MIN_HZ && q.v_max_hz + STEPPER_QSTOP_DECEL_HZ_10MS < axis.cur_freq_hz) {
        q.v_max_hz = (uint16_t)(axis.cur_freq_hz - STEPPER_QSTOP_DECEL_HZ_10MS);
    }
    StepperSpeedDecision_t d;
    StepperMotion_ComputeSpeedDecision(&q, &d);
    if (d.hard_limit_fault) { fault(SLAVE_FAULT_BIT_HARD_LIMIT, MOTION_CAN_FAULT_HARD_LIMIT, 0U); return; }
    if (StepperMotion_UpdateCompSat(&encoder, closed, q.target_in_deadband, desired, axis.cmd_step)) {
        fault(SLAVE_FAULT_BIT_STEP_LOSS_FATAL, MOTION_CAN_FAULT_STEP_LOSS_FATAL, STEPPER_AUX_STEP_COMP_SAT);
        return;
    }
    int32_t stop = bound(dir, closed);
    if (!d.keep_cur_dir || (d.next_freq_hz <= STEPPER_FREQ_MIN_HZ && dir == desired)) {
        int32_t target = axis.cmd_step + delta;
        stop = dir == STEPPER_DIR_FWD ? smaller(stop, target) : -smaller(-stop, -target);
    }
    if (!remaining(axis.actual_step, dir)) { apply(dir, 0U, axis.cmd_step, 0U); return; }
    apply(dir, d.next_freq_hz, stop, d.max_lease_steps);
}

static void control(const StepperSample_t *s)
{
    int32_t delta = axis.cmd_step - control_step;
    control_step = axis.cmd_step;
    if (axis.pb2_en && magnitude(delta) * 5 < expected_steps * 3) {
        if (++miss_ticks >= 2U) { StepperHw_Trip(BSP_SAFETY_EVT_TIM5_MISS, 0U); safety_events(); }
    } else { miss_ticks = 0U; }
    expected_steps = 0U;
    MotionCan_FaultCode_t code = StepperMotion_EncStep10ms(&encoder, s->raw16, axis.cmd_step, delta,
        axis.cur_dir, axis.pb2_en && (s->running || delta != 0),
        axis.sm.state == MOTION_CAN_STATE_OP_ENABLED && axis.homed, axis.sm.state == MOTION_CAN_STATE_HOMING);
    if (code != MOTION_CAN_FAULT_NONE) {
        fault(code == MOTION_CAN_FAULT_ENCODER_ERR ? SLAVE_FAULT_BIT_ENCODER : SLAVE_FAULT_BIT_STEP_LOSS_FATAL, code, 0U);
        return;
    }
    SlaveStepper_On10msControlTick(&axis, NULL, &bus, last_ms);
    if (!axis.pb2_en) { StepperHw_Off(); return; }
    if (axis.sm.state == MOTION_CAN_STATE_HOMING) { home_control(); }
    else if (axis.sm.state == MOTION_CAN_STATE_QUICK_STOP) {
        apply(axis.cur_dir, axis.cur_freq_hz, bound(axis.cur_dir, axis.sm.sub_mode == 0U),
              (uint16_t)((axis.cur_freq_hz + 99U) / 100U));
    } else if (tracking) { move_control(); }
}

static void feedback(void)
{
    uint8_t data[8], dlc;
    int32_t pos = axis.actual_step > 0 ? axis.actual_step / (int32_t)STEPPER_STEPS_PER_001MM : 0;
    MotionCan_StepperFeedbackFrame_t f = {axis.tx_seq, axis.sm.state, axis.sm.active_fault,
        (uint16_t)smaller(pos, UINT16_MAX), encoder.step_err, 0U};
    if (origin) { f.io_flags |= MOTION_CAN_STEPPER_IO_LEFT_LIMIT; }
    if (axis.homed) { f.io_flags |= MOTION_CAN_STEPPER_IO_HOMED; }
    if (encoder.step_warn_active) { f.io_flags |= MOTION_CAN_STEPPER_IO_STEP_WARN; }
    if (axis.cur_freq_hz) { f.io_flags |= MOTION_CAN_STEPPER_IO_MOVING; }
    if (MotionCan_EncodeStepperFeedback(&f, data, &dlc) == MOTION_CAN_OK && CanF4_Send(&bus, data)) {
        axis.tx_seq = (uint8_t)((axis.tx_seq + 1U) & 15U);
    }
}

bool SlaveApp_Init(void)
{
    bool feedback_enabled = STEPPER_CFG_HARD_LIMIT_FEEDBACK != 0U;
    SlaveStepper_Init(&axis, feedback_enabled);
    CanF4Core_Init(&bus);
    StepperDiag_Init(&diag);
    if (!StepperHw_Init(feedback_enabled)) { return false; }
    StepperMotion_EncInit(&encoder, StepperHw_Sample().raw16);
    control_ms = last_ms = StepperHw_Millis();
    safety_events();
    return CanF4_Start();
}

void SlaveApp_Run(void)
{
    uint32_t now = StepperHw_Millis();
    uint32_t elapsed = now - last_ms;
    if (!elapsed) { export_idle(); return; }
    last_ms = now;
    StepperHw_CheckPulse(elapsed);
    safety_events();
    CanF4_Poll(&bus, now);
    safety_events();
    uint32_t fence = CanF4_Fence();
    if (fence != consumed_fence) {
        consumed_fence = fence;
        axis.min_allowed_order = fence + 1U;
    }
    StepperSample_t s = StepperHw_Sample();
    capture(&s, elapsed);
    int64_t cnt = encoder.enc_total_cnt + (int16_t)(s.raw16 - encoder.last_raw16);
    if (elapsed != 1U) { high_ms = low_ms = 0U; }
    high_ms = s.origin ? (uint16_t)smaller(high_ms + 1, 1000) : 0U;
    low_ms = s.origin ? 0U : (uint16_t)smaller(low_ms + 1, 1000);
    if (high_ms > STEPPER_HOME_DEBOUNCE_TRIG_MS) { origin = true; }
    if (low_ms > STEPPER_HOME_DEBOUNCE_CLR_MS) { origin = false; }
    if (axis.pb2_en) { axis.cmd_step = s.cmd_step; }
    if (axis.sm.state == MOTION_CAN_STATE_HOMING && home.phase == STEPPER_HOME_SEEK2_SETTLE &&
        !home.settling && (int16_t)(s.raw16 - axis.standstill.last_raw16) > 0) {
        home.last_motion_step = previous_step;
    }
    previous_step = s.cmd_step;
    axis.actual_step = StepperMotion_EncCountsToSteps(cnt);
    /* 先结算上拍采样后已入队的帧。本拍到达的帧仍须让位于本拍到期的看门狗。 */
    CanF4Rx_t f;
    bool current = false;
    unsigned budget = 16U;
    bool powered = axis.pb2_en;
    bool was_powered = powered;
    while (budget && CanF4_Pop(&f)) {
        --budget;
        if (f.ms == now) { current = true; break; }
        if (now - f.ms == 1U) {
            SlaveStepper_CheckWatchdogs(&axis, NULL, &bus, f.ms);
            if (powered && !axis.pb2_en) { finish_off(&axis); }
            receive(&f, &s, cnt);
            powered = axis.pb2_en;
            was_powered |= powered;
        }
    }
    SlaveStepper_CheckWatchdogs(&axis, NULL, &bus, now);
    if (powered && !axis.pb2_en) { finish_off(&axis); }
    powered = axis.pb2_en;
    if (!was_powered || powered) {
        SlaveStepper_On1msSample(&axis, NULL, &bus, s.raw16, axis.actual_step, s.hard_low, now);
    }
    if (powered && !axis.pb2_en) { finish_off(&axis); }
    if (!axis.pb2_en) { StepperHw_Off(); }
    if (axis.homed) {
        if (axis.actual_step < STEPPER_PHYS_MIN_STEPS || axis.actual_step > STEPPER_PHYS_MAX_STEPS) {
            fault(SLAVE_FAULT_BIT_HARD_LIMIT, MOTION_CAN_FAULT_HARD_LIMIT, 0U);
        } else if (axis.cur_freq_hz && !remaining(axis.actual_step, axis.cur_dir)) {
            if (axis.cur_freq_hz > STEPPER_FREQ_MIN_HZ) {
                fault(SLAVE_FAULT_BIT_HARD_LIMIT, MOTION_CAN_FAULT_HARD_LIMIT, 0U);
            } else {
                apply(axis.cur_dir, 0U, axis.cmd_step, 0U);
                if (axis.sm.state == MOTION_CAN_STATE_QUICK_STOP) {
                    axis.qstop_zero_active = true;
                    axis.qstop_zero_since_ms = now;
                }
            }
        }
    }
    if (current) { receive(&f, &s, cnt); }
    while (budget && CanF4_Pop(&f)) { --budget; receive(&f, &s, cnt); }
    if (axis.sm.state == MOTION_CAN_STATE_HOMING) { home_sample(cnt, s.raw16); }
    if (now - control_ms >= STEPPER_CTRL_PERIOD_MS) {
        control_ms = now;
        control(&s);
        feedback();
    } else { (void)CanF4_Send(&bus, NULL); }
    StepperHw_Feed();
}
