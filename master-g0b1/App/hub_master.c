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
    uint16_t id = MOTION_CAN_ID_CTRL_FOC;
    if (phase == HUB_MODE_TX)
    {
        cmd.ctrl_cmd = MOTION_CAN_CTRL_SET_MODE;
        cmd.sub_mode = MOTION_CAN_FOC_MODE_POSITION;
    }
    else if (phase == HUB_ENABLE_TX) { cmd.ctrl_cmd = MOTION_CAN_CTRL_ENABLE; }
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

static void clear_motion(HubMaster_t *h)
{
    h->target_pos_mrad = 0;
    h->max_vel_crad_s = 0U;
    enter_idle_phase(h);
}

static void disable(HubMaster_t *h, HubOutput_t *out, uint32_t now, bool manual)
{
    const MotionCan_EstopFrame_t cmd = {.cmd = MOTION_CAN_ESTOP_SAFE_DISABLE};
    if (!manual)
    {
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
    clear_motion(h);
    out->cancel_ordinary = true;
    out->result = result;
}

static bool awaiting_tx(HubPhase_t phase)
{
    return phase == HUB_MODE_TX || phase == HUB_ENABLE_TX || phase == HUB_DISABLE_TX ||
           phase == HUB_CLEAR_TX || phase == HUB_RESET_TX;
}

static void complete_tx(HubMaster_t *h, const HubInput_t *in, HubOutput_t *out)
{
    const HubCompletion_t *done = &in->done;
    if (!awaiting_tx(h->phase) || !done->token || done->token != h->token || done->gen != h->fault_gen ||
        after(h->start_ms, done->ms) || after(done->ms, in->now_ms)) { return; }
    if (!done->sent)
    {
        out->result = HUB_TX_FAILED;
        if (h->phase == HUB_ENABLE_TX || h->phase == HUB_DISABLE_TX) { disable(h, out, in->now_ms, false); }
        else if (h->phase == HUB_MODE_TX) { abort_preparation(h, out, HUB_TX_FAILED); }
        else { enter_idle_phase(h); }
        return;
    }
    h->sent_ms = done->ms;
    switch (h->phase)
    {
        case HUB_MODE_TX: h->phase = HUB_SEED; break;
        case HUB_ENABLE_TX: h->phase = HUB_WAIT_OP; break;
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

static void finish_reset(HubMaster_t *h, HubOutput_t *out)
{
    /* 同一批反馈中后续故障仍能否决本次复位。 */
    h->state = MOTION_CAN_STATE_IDLE;
    h->first_fault = MOTION_CAN_FAULT_NONE;
    h->first_node = 0U;
    h->estop_level_cleared = false;
    out->release_latch = true;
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
    const bool active = h->phase == HUB_RUN;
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
    if (out->count) { return; }
    if (!idx && (h->phase == HUB_WAIT_OP || h->phase == HUB_WAIT_IDLE) && !after(ms, h->sent_ms)) { return; }
    if (!locked && !active && fb.state == MOTION_CAN_STATE_OP_ENABLED &&
        h->phase != HUB_DISABLE_TX && (idx || h->phase != HUB_WAIT_OP))
    {
        disable(h, out, now, false);
        return;
    }
    const bool revoke = !idx && preparing(h->phase) &&
                        (fb.state != MOTION_CAN_STATE_IDLE || fb.fault || !in_window(fb.pos_mrad));
    if (revoke) { abort_preparation(h, out, HUB_REJECTED); }
    if (!idx && h->phase == HUB_WAIT_OP && (!in_window(fb.pos_mrad) || fb.fault ||
        (fb.state != MOTION_CAN_STATE_OP_ENABLED && fb.state != MOTION_CAN_STATE_IDLE)))
    {
        disable(h, out, now, false);
        return;
    }
    fb.seq_gap_cnt = a->seq_gap_cnt;
    if (a->online)
    {
        const uint8_t delta = (uint8_t)((fb.last_seq - a->last_seq) & 15U);
        if (delta == 0U || delta > 7U)
        {
            /* 非推进帧不能刷新在线时间，撤单后也不能沿用上次窗内的 IDLE。 */
            if (revoke) { a->online = false; }
            return;
        }
        fb.seq_gap_cnt += delta - 1U;
    }
    fb.online = true;
    fb.last_rx_ms = ms;
    fb.last_seq_advance_ms = ms;
    *a = fb;
    if (locked)
    {
        reset_feedback(h, out, a, idx + 1U);
        return;
    }
    if (idx) { return; }
    if (h->phase == HUB_WAIT_OP && a->state == MOTION_CAN_STATE_OP_ENABLED)
    {
        h->target_pos_mrad = a->pos_mrad;
        h->state = MOTION_CAN_STATE_OP_ENABLED;
        h->phase = HUB_RUN;
        ++h->cmd_epoch;
    }
    else if (active && a->state != MOTION_CAN_STATE_OP_ENABLED)
    {
        /* 从站已进入受控快停时停止位置输出，继续提供会话心跳。 */
        clear_motion(h);
        h->state = MOTION_CAN_STATE_IDLE;
        out->cancel_ordinary = true;
    }
    else if (h->phase == HUB_WAIT_IDLE && ready(a)) { enter_idle_phase(h); }
}

static void command(HubMaster_t *h, const HubInput_t *in, HubOutput_t *out)
{
    const HubCommand_t *cmd = &in->cmd;
    if (cmd->kind == HUB_CMD_NONE) { return; }
    out->result = HUB_REJECTED;
    if (cmd->epoch != h->cmd_epoch) { return; }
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
    else if (cmd->node == 1U && cmd->kind == HUB_CMD_ENABLE && h->phase == HUB_IDLE && ready(&h->axis[0]))
    {
        control(h, out, HUB_MODE_TX, in->now_ms);
    }
    else if (cmd->node == 1U && cmd->kind == HUB_CMD_TARGET && h->phase == HUB_RUN && in_window(cmd->pos_mrad) &&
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
    if (h->phase == HUB_RUN)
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
    else if (h->dual && !(tick & 1U))
    {
        /* 预留轴只发未使能的保持帧。 */
        const MotionCan_StepperCmdFrame_t hold = {.seq = h->hold_seq, .mode = MOTION_CAN_STEPPER_MODE_HOLD};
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
        if (h->phase == HUB_RUN && a->state == MOTION_CAN_STATE_OP_ENABLED &&
            now - a->last_seq_advance_ms >= MASTER_FEEDBACK_MS)
        {
            latch(h, out, MOTION_CAN_FAULT_CAN_WDG_TIMEOUT, 0U, true);
            return;
        }
        if (now - a->last_rx_ms > MASTER_ONLINE_MS) { a->online = false; }
    }
    const uint32_t age = now - h->start_ms;
    if (preparing(h->phase) && (!h->axis[0].online || age >= MASTER_MODE_TIMEOUT_MS))
    {
        abort_preparation(h, out, HUB_TIMEOUT);
    }
    const bool enabling = h->phase == HUB_ENABLE_TX || h->phase == HUB_WAIT_OP;
    const bool resetting = h->phase == HUB_RESET_TX || h->phase == HUB_WAIT_RESET;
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
    if (!out->count) { complete_tx(h, in, out); }
    /* 封波、超时或发送失败均不能吞掉同批后续的致命反馈。 */
    for (unsigned i = 0U; i < in->rx_count && i < MASTER_FEEDBACK_DEPTH; ++i)
    {
        receive(h, out, &in->rx[i], now);
        if ((out->count && h->state == MOTION_CAN_STATE_FAULT_LATCHED) || out->result == HUB_RESET_REFUSED) { return; }
    }
    if (out->count || out->result != HUB_OK) { return; }
    if (h->state == MOTION_CAN_STATE_FAULT_LATCHED && !h->reset_mask)
    {
        finish_reset(h, out);
        return;
    }
    if ((h->phase == HUB_ENABLE_TX || h->phase == HUB_WAIT_OP) && age >= MASTER_ENABLE_MS)
    {
        out->result = HUB_TIMEOUT;
        disable(h, out, now, false);
        return;
    }
    if (h->phase == HUB_SEED && now - h->sent_ms >= MASTER_SEED_MS && ready(&h->axis[0]) &&
        after(h->axis[0].last_rx_ms, h->sent_ms))
    {
        control(h, out, HUB_ENABLE_TX, now);
    }
    else { command(h, in, out); }
    if (h->state != MOTION_CAN_STATE_FAULT_LATCHED && h->phase != HUB_DISABLE_TX && h->phase != HUB_WAIT_IDLE)
    {
        periodic(h, out, tick);
    }
}
