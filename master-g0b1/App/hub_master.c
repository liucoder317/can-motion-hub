#include "hub_master.h"
#include "master_cfg.h"

#include <stddef.h>

static bool after(uint32_t a, uint32_t b)
{
    return a != b && (a - b) < 0x80000000UL;
}

static bool in_window(int32_t pos)
{
    return pos >= -MASTER_POS_LIMIT_MRAD && pos <= MASTER_POS_LIMIT_MRAD;
}

bool HubEvents_Emcy(HubEvents_t *events, const HubRx_t *rx, bool dual, bool latched)
{
    uint8_t node;
    if (rx->id == MOTION_CAN_ID_EMCY_FOC) { node = MOTION_CAN_NODE_FOC_G431; }
    else if (dual && rx->id == MOTION_CAN_ID_EMCY_STEPPER) { node = MOTION_CAN_NODE_STEPPER_F405; }
    else { return false; }
    MotionCan_EmcyFrame_t emcy;
    if (MotionCan_DecodeEmcy(rx->data, rx->dlc, &emcy) != MOTION_CAN_OK) { return false; }
    const HubFault_t event = {.node = node, .code = emcy.fault_code, .aux = emcy.aux_value, .ms = rx->rx_tick_ms};
    if (emcy.severity == MOTION_CAN_SEV_WARN)
    {
        events->warn = event;
        ++events->warn_count;
        return false;
    }
    if (latched && emcy.fault_code == MOTION_CAN_FAULT_ESTOP_BROADCAST)
    {
        ++events->echo_count;
        return false;
    }
    if (events->fatal.code == MOTION_CAN_FAULT_NONE) { events->fatal = event; }
    return true;
}

HubFault_t HubEvents_TakeFatal(HubEvents_t *events)
{
    const HubFault_t event = events->fatal;
    events->fatal = (HubFault_t){.code = MOTION_CAN_FAULT_NONE};
    return event;
}

void HubMaster_Init(HubMaster_t *h, bool dual)
{
    *h = (HubMaster_t){.state = MOTION_CAN_STATE_IDLE, .dual = dual};
}

static HubTx_t *frame(HubMaster_t *h, HubOutput_t *out, uint16_t id)
{
    HubTx_t *tx = &out->tx[out->count++];
    tx->id = id;
    tx->gen = h->fault_gen;
    return tx;
}

static void transaction(HubMaster_t *h, HubTx_t *tx, HubPhase_t phase, uint32_t now)
{
    if (++h->token == 0U) { ++h->token; }
    tx->token = h->token;
    h->phase = phase;
    h->start_ms = now;
    ++h->cmd_epoch;
}

static void control(HubMaster_t *h, HubOutput_t *out, HubPhase_t phase, uint32_t now)
{
    MotionCan_CtrlFrame_t cmd = {.ctrl_cmd = MOTION_CAN_CTRL_SET_MODE};
    uint16_t id = h->manage_node == 2U ? MOTION_CAN_ID_CTRL_STEPPER : MOTION_CAN_ID_CTRL_FOC;
    if (phase == HUB_MODE_TX)
    {
        cmd.ctrl_cmd = MOTION_CAN_CTRL_SET_MODE;
        cmd.sub_mode = MOTION_CAN_FOC_MODE_POSITION;
    }
    else if (phase == HUB_ENABLE_TX) { cmd.ctrl_cmd = MOTION_CAN_CTRL_ENABLE; }
    else if (phase == HUB_HOME_TX) { cmd.ctrl_cmd = MOTION_CAN_CTRL_HOMING; }
    else if (phase == HUB_AXIS_OFF_TX) { cmd.ctrl_cmd = MOTION_CAN_CTRL_DISABLE; }
    else
    {
        cmd.ctrl_cmd = MOTION_CAN_CTRL_FAULT_RESET;
        if (h->reset_node == 2U) { id = MOTION_CAN_ID_CTRL_STEPPER; }
    }
    HubTx_t *tx = frame(h, out, id);
    (void)MotionCan_EncodeCtrl(&cmd, tx->data, &tx->dlc);
    transaction(h, tx, phase, now);
}

/* 事务退出时一并作废等待期间收完的普通命令。 */
static void enter_idle_phase(HubMaster_t *h)
{
    h->phase = HUB_IDLE;
    ++h->cmd_epoch;
}

static void resume_periodic(HubMaster_t *h)
{
    bool running = h->axis[0].active || h->axis[1].active;
    h->phase = running ? HUB_RUN : HUB_IDLE;
    h->state = running ? MOTION_CAN_STATE_OP_ENABLED : MOTION_CAN_STATE_IDLE;
    ++h->cmd_epoch;
}

static void clear_motion(HubMaster_t *h)
{
    h->pending.kind = HUB_CMD_NONE;
    h->axis[0].stopping = h->axis[1].stopping = false;
    h->axis[0].active = h->axis[1].active = h->axis[1].homing = false;
    h->moving = false;
    h->idle_mask = h->dual ? 3U : 1U;
    h->target_pos_mrad = 0;
    h->max_vel_crad_s = 0U;
    enter_idle_phase(h);
}

static void disable(HubMaster_t *h, HubOutput_t *out, uint32_t now, bool manual)
{
    const MotionCan_EstopFrame_t cmd = {.cmd = MOTION_CAN_ESTOP_SAFE_DISABLE};
    if (!manual)
    {
        if (h->phase != HUB_DISABLE_TX && h->phase != HUB_WAIT_IDLE) { h->disable_since_ms = now; }
        for (unsigned i = 0; i < 2U; ++i) { h->axis[i].awaiting_stop |= h->axis[i].active; }
        clear_motion(h);
        h->warning_latched = true;
        h->state = MOTION_CAN_STATE_IDLE;
        out->cancel_ordinary = true;
    }
    HubTx_t *tx = frame(h, out, MOTION_CAN_ID_ESTOP);
    (void)MotionCan_EncodeEstop(&cmd, tx->data, &tx->dlc);
    transaction(h, tx, manual ? HUB_CLEAR_TX : HUB_DISABLE_TX, now);
}

static void latch(HubMaster_t *h, HubOutput_t *out, MotionCan_FaultCode_t code, uint8_t source, bool broadcast)
{
    if (h->first_fault == MOTION_CAN_FAULT_NONE)
    {
        h->first_fault = code;
        h->first_node = source;
    }
    clear_motion(h);
    h->axis[0].awaiting_stop = h->axis[1].awaiting_stop = false;
    h->state = MOTION_CAN_STATE_FAULT_LATCHED;
    h->estop_level_cleared = false;
    h->reset_mask = h->dual ? 3U : 1U;
    h->axis[0].online = false;
    h->axis[1].online = false;
    if (broadcast)
    {
        out->cancel_ordinary = true;
        const MotionCan_EstopFrame_t cmd = {.cmd = MOTION_CAN_ESTOP_LATCH, .src_node = source};
        HubTx_t *tx = frame(h, out, MOTION_CAN_ID_ESTOP);
        (void)MotionCan_EncodeEstop(&cmd, tx->data, &tx->dlc);
    }
}

static bool preparing(HubPhase_t phase)
{
    return phase == HUB_MODE_TX || phase == HUB_SEED;
}

static void abort_preparation(HubMaster_t *h, HubOutput_t *out, HubResult_t result)
{
    h->pending.kind = HUB_CMD_NONE;
    resume_periodic(h);
    out->cancel_ordinary = true;
    out->result = result;
}

static bool awaiting_tx(HubPhase_t phase)
{
    return phase == HUB_MODE_TX || phase == HUB_ENABLE_TX || phase == HUB_DISABLE_TX ||
           phase == HUB_CLEAR_TX || phase == HUB_RESET_TX || phase == HUB_HOME_TX || phase == HUB_AXIS_OFF_TX;
}

static void complete_tx(HubMaster_t *h, const HubInput_t *in, HubOutput_t *out)
{
    const HubCompletion_t *done = &in->done;
    if (!awaiting_tx(h->phase) || !done->token || done->token != h->token || done->gen != h->fault_gen ||
        after(h->start_ms, done->ms) || after(done->ms, in->now_ms)) { return; }
    if (!done->sent)
    {
        out->result = HUB_TX_FAILED;
        if (h->phase == HUB_ENABLE_TX || h->phase == HUB_HOME_TX || h->phase == HUB_AXIS_OFF_TX || h->phase == HUB_DISABLE_TX) { disable(h, out, in->now_ms, false); }
        else if (h->phase == HUB_MODE_TX) { abort_preparation(h, out, HUB_TX_FAILED); }
        else { enter_idle_phase(h); }
        return;
    }
    h->sent_ms = done->ms;
    switch (h->phase)
    {
        case HUB_MODE_TX: h->phase = HUB_SEED; break;
        case HUB_ENABLE_TX: h->phase = HUB_WAIT_OP; break;
        case HUB_HOME_TX: h->phase = HUB_WAIT_HOME; break;
        case HUB_AXIS_OFF_TX: h->phase = HUB_WAIT_OFF; break;
        case HUB_DISABLE_TX: h->phase = HUB_WAIT_IDLE; break;
        case HUB_CLEAR_TX:
            h->estop_level_cleared = true;
            enter_idle_phase(h);
            break;
        case HUB_RESET_TX: h->phase = HUB_WAIT_RESET; break;
        default: break;
    }
}

static bool decode(const HubRx_t *rx, HubAxis_t *a)
{
    if (rx->id == MOTION_CAN_ID_TPDO1_FOC)
    {
        MotionCan_FocFeedbackFrame_t fb;
        if (MotionCan_DecodeFocFeedback(rx->data, rx->dlc, &fb) != MOTION_CAN_OK) { return false; }
        a->state = fb.state;
        a->fault = fb.fault_code;
        a->pos_mrad = fb.pos_mrad;
        a->last_seq = fb.seq;
    }
    else if (rx->id == MOTION_CAN_ID_TPDO1_STEPPER)
    {
        MotionCan_StepperFeedbackFrame_t fb;
        if (MotionCan_DecodeStepperFeedback(rx->data, rx->dlc, &fb) != MOTION_CAN_OK || rx->data[7]) { return false; }
        a->pos_001mm = fb.actual_pos_001mm;
        a->homed = (fb.io_flags & MOTION_CAN_STEPPER_IO_HOMED) != 0U;
        a->state = fb.state;
        a->fault = fb.fault_code;
        a->last_seq = fb.seq;
    }
    else { return false; }
    return true;
}

static bool ready(const HubAxis_t *a)
{
    return a->online && a->state == MOTION_CAN_STATE_IDLE && a->fault == MOTION_CAN_FAULT_NONE && in_window(a->pos_mrad);
}

static void reset_feedback(HubMaster_t *h, HubOutput_t *out, const HubAxis_t *a, unsigned node)
{
    if (h->phase != HUB_WAIT_RESET || node != h->reset_node || !after(a->last_rx_ms, h->sent_ms)) { return; }
    enter_idle_phase(h);
    if (a->state != MOTION_CAN_STATE_IDLE || a->fault != MOTION_CAN_FAULT_NONE)
    {
        out->result = HUB_RESET_REFUSED;
        return;
    }
    h->reset_mask &= (uint8_t)~(1U << (node - 1U));
}

void HubMaster_ReleaseConfirmed(HubMaster_t *h, uint32_t gen)
{
    if (h->phase != HUB_UNLOCK_QUIET || h->fault_gen != gen || h->reset_mask) { return; }
    enter_idle_phase(h);
    h->state = MOTION_CAN_STATE_IDLE;
    h->first_fault = MOTION_CAN_FAULT_NONE;
    h->first_node = 0U;
    h->estop_level_cleared = false;
}

static void receive(HubMaster_t *h, HubOutput_t *out, const HubRx_t *rx, uint32_t now)
{
    HubAxis_t fb = {0};
    const uint32_t ms = rx->rx_tick_ms;
    if (rx->gen != h->fault_gen || now - ms > MASTER_ONLINE_MS || !decode(rx, &fb)) { return; }
    const unsigned idx = rx->id == MOTION_CAN_ID_TPDO1_FOC ? 0U : 1U;
    if (idx && !h->dual) { return; }
    HubAxis_t *a = &h->axis[idx];
    if (a->online && after(a->last_rx_ms, ms)) { return; }
    const bool active = a->active;
    const bool selected = h->manage_node == idx + 1U;
    const bool locked = h->state == MOTION_CAN_STATE_FAULT_LATCHED;
    if (locked && (fb.state != MOTION_CAN_STATE_IDLE || fb.fault != MOTION_CAN_FAULT_NONE))
    {
        /* 非推进序号不能证明复位成功，但危险状态仍须阻止解锁。 */
        const uint8_t bit = (uint8_t)(1U << idx);
        if (!(h->reset_mask & bit)) { out->result = HUB_RESET_REFUSED; }
        h->reset_mask |= bit;
    }
    /* 冷启动可能错过一次性 EMCY。首次可信致命反馈经调度层同步锁住发送门禁。 */
    if (!locked && (fb.state == MOTION_CAN_STATE_FAULT_LATCHED ||
                    MotionCan_GetFaultSeverity(fb.fault) == MOTION_CAN_SEV_FATAL_LATCH ||
                    (active && !in_window(fb.pos_mrad))))
    {
        /* 同批较早的意外使能可能已安排封波，致命锁存必须取代它。 */
        *out = (HubOutput_t){0};
        latch(h, out, fb.fault ? fb.fault : MOTION_CAN_FAULT_INTERNAL, (uint8_t)(idx + 1U), true);
        return;
    }
    /* 首次活动即启动监督，包含尚不能用于确认事务的同毫秒反馈。
       登记滚码防止原帧重放，只有新鲜的推进帧才可确认使能或回零。 */
    const bool moving = fb.state == MOTION_CAN_STATE_OP_ENABLED || (idx && fb.state == MOTION_CAN_STATE_HOMING) ||
                        fb.state == MOTION_CAN_STATE_QUICK_STOP;
    const bool expected = selected && (h->phase == HUB_WAIT_OP || h->phase == HUB_ENABLE_TX ||
        h->phase == HUB_HOME_TX || h->phase == HUB_WAIT_HOME || h->phase == HUB_AXIS_OFF_TX || h->phase == HUB_WAIT_OFF);
    const bool before_ack = (h->phase == HUB_WAIT_IDLE || (selected && (h->phase == HUB_WAIT_OP ||
        h->phase == HUB_WAIT_HOME || h->phase == HUB_WAIT_OFF))) && !after(ms, h->sent_ms);
    if (!locked && !active && moving && !a->awaiting_stop) {
        a->awaiting_stop = true;
        a->last_seq_advance_ms = ms;
        if (h->phase == HUB_WAIT_IDLE || h->phase == HUB_DISABLE_TX) { h->idle_mask |= (uint8_t)(1U << idx); }
    }
    /* 先按到达时刻登记推进，再判定事务确认资格。不能用于确认的帧
       也消耗滚码，否则稍后重放同一序号会错误延长反馈期限。 */
    const uint8_t delta = (uint8_t)((fb.last_seq - a->last_seq) & 15U);
    const bool advances = !a->online || (delta != 0U && delta <= 7U);
    if (advances) {
        fb.seq_gap_cnt = a->seq_gap_cnt;
        if (a->online) { fb.seq_gap_cnt += delta - 1U; }
        fb.active = active;
        fb.awaiting_stop = a->awaiting_stop;
        fb.stopping = a->stopping;
        fb.homing = a->homing;
        fb.online = true;
        fb.last_rx_ms = ms;
        fb.last_seq_advance_ms = ms;
        *a = fb;
    }
    if (out->count || before_ack) { return; }
    if (selected && h->phase == HUB_WAIT_HOME && fb.state == MOTION_CAN_STATE_OP_ENABLED) {
        disable(h, out, now, false);
        return;
    }
    if (!locked && !active && moving && h->phase != HUB_DISABLE_TX && h->phase != HUB_WAIT_IDLE && !expected)
    {
        disable(h, out, now, false);
        return;
    }
    const bool revoke = !idx && preparing(h->phase) &&
                        (fb.state != MOTION_CAN_STATE_IDLE || fb.fault || !in_window(fb.pos_mrad));
    if (revoke) { abort_preparation(h, out, HUB_REJECTED); }
    if (selected && h->phase == HUB_WAIT_OP && (!in_window(fb.pos_mrad) || fb.fault ||
        (fb.state != MOTION_CAN_STATE_OP_ENABLED && fb.state != MOTION_CAN_STATE_IDLE)))
    {
        disable(h, out, now, false);
        return;
    }
    if (!advances) {
        if (revoke) { a->online = false; }
        return;
    }
    if (locked)
    {
        reset_feedback(h, out, a, idx + 1U);
        return;
    }
    if (selected && (h->phase == HUB_AXIS_OFF_TX || h->phase == HUB_WAIT_OFF)) {
        if (h->phase == HUB_WAIT_OFF && ready(a)) {
            a->active = a->homing = a->stopping = a->awaiting_stop = false;
            resume_periodic(h);
        }
        return;
    }
    if (selected && h->phase == HUB_WAIT_OP && a->state == MOTION_CAN_STATE_OP_ENABLED)
    {
        if (idx) { h->moving = false; }
        else { h->target_pos_mrad = a->pos_mrad; }
        a->active = true;
        a->awaiting_stop = false;
        resume_periodic(h);
    }
    else if (selected && h->phase == HUB_WAIT_HOME && a->state == MOTION_CAN_STATE_HOMING)
    {
        a->active = a->homing = true;
        a->awaiting_stop = false;
        resume_periodic(h);
    }
    else if (active && (a->stopping || a->state != (a->homing ? MOTION_CAN_STATE_HOMING : MOTION_CAN_STATE_OP_ENABLED)))
    {
        if (a->state != MOTION_CAN_STATE_IDLE && a->state != MOTION_CAN_STATE_QUICK_STOP) {
            disable(h, out, now, false);
            return;
        }
        if (!a->stopping && !a->homing) { out->cancel_ordinary = true; }
        a->stopping = a->state == MOTION_CAN_STATE_QUICK_STOP;
        a->active = a->stopping;
        a->homing = false;
        if (idx) { h->moving = false; }
        else { h->target_pos_mrad = 0; }
        if (h->phase == HUB_RUN && !a->stopping) {
            /* 仅本轴退出时保留对端已排队的失能请求，故障或全网封波仍清队。 */
            bool keep_disable = h->pending.kind == HUB_CMD_DISABLE && h->pending.epoch == h->cmd_epoch &&
                                h->pending.node != idx + 1U;
            resume_periodic(h);
            if (keep_disable) { h->pending.epoch = h->cmd_epoch; }
        }
    }
    else if (h->phase == HUB_WAIT_IDLE && ready(a)) {
        a->awaiting_stop = false;
        h->idle_mask &= (uint8_t)~(1U << idx);
        if (!h->idle_mask) { enter_idle_phase(h); }
    }
}

static void command(HubMaster_t *h, const HubInput_t *in, HubOutput_t *out, bool slot)
{
    HubCommand_t request = in->cmd;
    if (h->pending.kind != HUB_CMD_NONE) {
        request = h->pending;
        if (in->now_ms - h->queued_ms > 20U) {
            h->pending.kind = HUB_CMD_NONE;
            out->result = HUB_TIMEOUT;
            return;
        }
        if (!slot) { return; }
        h->pending.kind = HUB_CMD_NONE;
    }
    const HubCommand_t *cmd = &request;
    if (cmd->kind == HUB_CMD_NONE) { return; }
    out->result = HUB_REJECTED;
    if (cmd->epoch != h->cmd_epoch || (h->phase != HUB_IDLE && h->phase != HUB_RUN)) { return; }
    if (cmd->kind != HUB_CMD_TARGET && cmd->kind != HUB_CMD_MOVE && !slot) {
        h->pending = request;
        h->queued_ms = in->now_ms;
        out->result = HUB_OK;
        return;
    }
    if (cmd->kind == HUB_CMD_MOVE && h->axis[1].stopping) { return; }
    if (cmd->kind == HUB_CMD_TARGET && h->axis[0].stopping) { return; }
    h->manage_node = cmd->node;
    if (h->state == MOTION_CAN_STATE_FAULT_LATCHED)
    {
        if (h->phase != HUB_IDLE || !in->tx_quiet || !in->safety_latch) { return; }
        if (cmd->kind == HUB_CMD_CLEAR) { disable(h, out, in->now_ms, true); }
        else if (cmd->kind == HUB_CMD_RESET && h->estop_level_cleared &&
                 (cmd->node == 1U || (cmd->node == 2U && h->dual)))
        {
            h->reset_node = cmd->node;
            control(h, out, HUB_RESET_TX, in->now_ms);
        }
        else { return; }
    }
    else if (cmd->node == 2U && h->dual && cmd->kind == HUB_CMD_MOVE && h->axis[1].active && !h->axis[1].homing &&
             cmd->pos_001mm <= HUB_STROKE_001MM && cmd->freq_hz >= MOTION_CAN_STEPPER_FREQ_MIN_HZ &&
             cmd->freq_hz <= MOTION_CAN_STEPPER_FREQ_MAX_HZ)
    {
        h->moving = true;
        h->target_001mm = cmd->pos_001mm;
        h->freq_hz = cmd->freq_hz;
    }
    else if (cmd->kind == HUB_CMD_DISABLE && (cmd->node == 1U || (cmd->node == 2U && h->dual)))
    {
        HubAxis_t *a = &h->axis[cmd->node - 1U];
        a->stopping = true;
        if (cmd->node == 2U) { h->moving = false; }
        control(h, out, HUB_AXIS_OFF_TX, in->now_ms);
    }
    else if (cmd->node == 2U && h->dual && ready(&h->axis[1]) &&
             (cmd->kind == HUB_CMD_HOME || (cmd->kind == HUB_CMD_ENABLE && h->axis[1].homed)))
    {
        control(h, out, cmd->kind == HUB_CMD_HOME ? HUB_HOME_TX : HUB_ENABLE_TX, in->now_ms);
    }
    else if (cmd->node == 1U && cmd->kind == HUB_CMD_ENABLE && ready(&h->axis[0]))
    {
        control(h, out, HUB_MODE_TX, in->now_ms);
    }
    else if (cmd->node == 1U && cmd->kind == HUB_CMD_TARGET && h->axis[0].active && in_window(cmd->pos_mrad) &&
             (!cmd->max_vel_crad_s || (cmd->max_vel_crad_s >= MOTION_CAN_POS_MIN_CRAD_S &&
                                       cmd->max_vel_crad_s <= MOTION_CAN_POS_MAX_CRAD_S)))
    {
        h->target_pos_mrad = cmd->pos_mrad;
        h->max_vel_crad_s = cmd->max_vel_crad_s;
    }
    else { return; }
    out->result = HUB_OK;
}

static void periodic(HubMaster_t *h, HubOutput_t *out, unsigned tick)
{
    if (h->axis[0].active && !h->axis[0].stopping)
    {
        const MotionCan_PosCmdFrame_t pos = {.seq = h->pos_seq++, .target_pos_mrad = h->target_pos_mrad,
                                              .max_vel_crad_s = h->max_vel_crad_s};
        HubTx_t *tx = frame(h, out, MOTION_CAN_ID_RPDO2_POS_FOC);
        (void)MotionCan_EncodePosCmd(&pos, tx->data, &tx->dlc);
    }
    if (tick == MASTER_HEARTBEAT_PHASE)
    {
        const MotionCan_HeartbeatFrame_t hb = {.master_state = h->state, .seq = h->hb_seq++};
        HubTx_t *tx = frame(h, out, MOTION_CAN_ID_HEARTBEAT);
        (void)MotionCan_EncodeHeartbeat(&hb, tx->data, &tx->dlc);
    }
    else if (h->dual && h->axis[1].active && !h->axis[1].stopping && !h->axis[1].homing && !(tick & 1U))
    {
        const MotionCan_StepperCmdFrame_t hold = {.seq = h->hold_seq,
            .mode = h->moving ? MOTION_CAN_STEPPER_MODE_ABS : MOTION_CAN_STEPPER_MODE_HOLD,
            .target_pos_001mm = h->moving ? h->target_001mm : 0U,
            .max_freq_hz = h->moving ? h->freq_hz : 0U};
        HubTx_t *tx = frame(h, out, MOTION_CAN_ID_RPDO1_STEPPER);
        (void)MotionCan_EncodeStepperCmd(&hold, tx->data, &tx->dlc);
        h->hold_seq = (h->hold_seq + 1U) & 15U;
    }
}

void HubMaster_Step5ms(HubMaster_t *h, const HubInput_t *in, HubOutput_t *out)
{
    *out = (HubOutput_t){0};
    const uint32_t now = in->now_ms;
    const unsigned tick = h->phase_tick;
    h->phase_tick = (h->phase_tick + 1U) % MASTER_HEARTBEAT_TICKS;
    if (h->fault_gen != in->fault_gen || ((in->safety_latch || in->bus_off) && h->state != MOTION_CAN_STATE_FAULT_LATCHED))
    {
        h->fault_gen = in->fault_gen;
        MotionCan_FaultCode_t code = in->fault.code;
        if (!code) { code = in->bus_off ? MOTION_CAN_FAULT_CAN_BUS_OFF : MOTION_CAN_FAULT_INTERNAL; }
        latch(h, out, code, in->fault.node, false);
        return;
    }
    if (in->bus_off) { return; }
    /* 先检查上一次有效推进的期限，再处理本拍任何积压或迟到的反馈。 */
    for (unsigned i = 0U; i < (h->dual ? 2U : 1U); ++i)
    {
        HubAxis_t *a = &h->axis[i];
        if ((a->active || a->awaiting_stop) && now - a->last_seq_advance_ms >= MASTER_FEEDBACK_MS)
        {
            latch(h, out, MOTION_CAN_FAULT_CAN_WDG_TIMEOUT, 0U, true);
            return;
        }
        if (now - a->last_rx_ms > MASTER_ONLINE_MS) {
            a->online = false;
            if (h->state == MOTION_CAN_STATE_FAULT_LATCHED) { h->reset_mask |= (uint8_t)(1U << i); }
        }
    }
    const uint32_t age = now - h->start_ms;
    if (preparing(h->phase) && (!h->axis[0].online || age >= MASTER_MODE_TIMEOUT_MS))
    {
        abort_preparation(h, out, HUB_TIMEOUT);
    }
    const bool enabling = h->phase == HUB_ENABLE_TX || h->phase == HUB_WAIT_OP;
    const bool resetting = h->phase == HUB_RESET_TX || h->phase == HUB_WAIT_RESET;
    const bool slot = !h->dual || ((tick & 1U) && tick != MASTER_HEARTBEAT_PHASE);
    const bool disabling = h->phase == HUB_DISABLE_TX || h->phase == HUB_WAIT_IDLE ||
                           h->phase == HUB_AXIS_OFF_TX || h->phase == HUB_WAIT_OFF;
    const bool homing = h->phase == HUB_HOME_TX || h->phase == HUB_WAIT_HOME;
    const uint32_t stop_age = h->phase == HUB_DISABLE_TX || h->phase == HUB_WAIT_IDLE ? now - h->disable_since_ms : age;
    if ((disabling || homing) && stop_age >= MASTER_RESET_MS) {
        out->result = HUB_TIMEOUT;
        latch(h, out, MOTION_CAN_FAULT_CAN_WDG_TIMEOUT, h->manage_node, true);
        return;
    }
    if (enabling && age > MASTER_ENABLE_MS)
    {
        out->result = HUB_TIMEOUT;
        disable(h, out, now, false);
    }
    if ((resetting || h->phase == HUB_CLEAR_TX) && age >= MASTER_RESET_MS)
    {
        out->result = HUB_TIMEOUT;
        out->cancel_ordinary = true;
        enter_idle_phase(h);
        return;
    }
    if (!out->count) {
        const bool valid_done = in->done.token == h->token && in->done.gen == h->fault_gen &&
                                in->done.ms - h->start_ms <= MASTER_ENABLE_MS;
        if (age <= MASTER_ENABLE_MS || valid_done) { complete_tx(h, in, out); }
    }
    if (!out->count && awaiting_tx(h->phase) && age >= MASTER_ENABLE_MS) {
        out->result = HUB_TIMEOUT;
        out->cancel_ordinary = true;
        if (homing || disabling || enabling) { disable(h, out, now, false); }
        else if (preparing(h->phase)) { abort_preparation(h, out, HUB_TIMEOUT); }
        else { enter_idle_phase(h); }
    }
    /* 同拍刚从任务队列取出的失能也先进入相位队列。后续本轴退出、
       对端正常收尾、全网封波及故障统一走同一套代次判定。 */
    if (h->phase == HUB_RUN && h->pending.kind == HUB_CMD_NONE && in->cmd.kind == HUB_CMD_DISABLE &&
        in->cmd.epoch == h->cmd_epoch && (in->cmd.node == 1U || (h->dual && in->cmd.node == 2U))) {
        h->pending = in->cmd;
        h->queued_ms = now;
    }
    /* 封波、超时或发送失败均不能吞掉同批后续的致命反馈。 */
    for (unsigned i = 0U; i < in->rx_count && i < MASTER_FEEDBACK_DEPTH; ++i)
    {
        receive(h, out, &in->rx[i], now);
        if (out->count && h->state == MOTION_CAN_STATE_FAULT_LATCHED) { return; }
    }
    if (out->count) { return; }
    if (h->state == MOTION_CAN_STATE_FAULT_LATCHED && !h->reset_mask && out->result == HUB_OK)
    {
        if (h->phase != HUB_UNLOCK_QUIET) { h->phase = HUB_UNLOCK_QUIET; h->start_ms = now; }
        if (now - h->start_ms > HUB_UNLOCK_MS) {
            h->reset_mask = h->dual ? 3U : 1U;
            enter_idle_phase(h);
            out->result = HUB_TIMEOUT;
        } else { out->release_latch = in->tx_quiet && in->safety_latch; }
        return;
    }
    if (h->phase == HUB_UNLOCK_QUIET) { enter_idle_phase(h); }
    if (out->result != HUB_OK) {
        if (h->dual && !out->cancel_ordinary) { periodic(h, out, tick); }
        return;
    }
    if ((h->phase == HUB_ENABLE_TX || h->phase == HUB_WAIT_OP) && age >= MASTER_ENABLE_MS)
    {
        out->result = HUB_TIMEOUT;
        disable(h, out, now, false);
        return;
    }
    if (slot && h->phase == HUB_SEED && now - h->sent_ms >= MASTER_SEED_MS && ready(&h->axis[0]) &&
        after(h->axis[0].last_rx_ms, h->sent_ms))
    {
        control(h, out, HUB_ENABLE_TX, now);
    }
    else { command(h, in, out, slot); }
    if ((h->dual || h->state != MOTION_CAN_STATE_FAULT_LATCHED) && h->phase != HUB_DISABLE_TX && h->phase != HUB_WAIT_IDLE)
    {
        periodic(h, out, tick);
    }
}
