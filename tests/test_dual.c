#include "hub_master.h"
#include "master_cfg.h"
#include "bsp_can_g0_core.h"
#include "motion_can_proto.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static HubMaster_t hub;
static HubInput_t input;
static HubOutput_t output;
static HubRx_t rx[2];
static uint8_t seq[2];

static void init(unsigned phase)
{
    HubMaster_Init(&hub, true);
    hub.phase_tick = (uint8_t)phase;
    input = (HubInput_t){.tx_quiet = true, .rx = rx};
    seq[0] = seq[1] = 0U;
}

static void report(unsigned node, MotionCan_State_t state, uint32_t ms)
{
    HubRx_t *f = &rx[input.rx_count++];
    *f = (HubRx_t){.id = (uint16_t)(0x180U + node), .rx_tick_ms = ms, .gen = input.fault_gen};
    uint8_t n = seq[node-1U]++ & 15U;
    if (node == 1U) {
        MotionCan_FocFeedbackFrame_t fb = {.seq = n, .state = state};
        assert(MotionCan_EncodeFocFeedback(&fb, f->data, &f->dlc) == MOTION_CAN_OK);
    } else {
        MotionCan_StepperFeedbackFrame_t fb = {.seq = n, .state = state, .io_flags = MOTION_CAN_STEPPER_IO_HOMED};
        assert(MotionCan_EncodeStepperFeedback(&fb, f->data, &f->dlc) == MOTION_CAN_OK);
    }
}

static HubTx_t *find_tx(unsigned id)
{
    for (unsigned i = 0; i < output.count; ++i) {
        if (output.tx[i].id == id) { return &output.tx[i]; }
    }
    return NULL;
}

static void tick(uint32_t now, HubCommandKind_t kind, unsigned node)
{
    input.now_ms = now;
    input.cmd = (HubCommand_t){.kind = kind, .node = (uint8_t)node, .epoch = hub.cmd_epoch,
                               .pos_001mm = 24000U, .freq_hz = 5000U};
    HubMaster_Step5ms(&hub, &input, &output);
    assert(output.count <= HUB_MAX_TX_PER_STEP);
    input.rx_count = 0U;
    input.done = (HubCompletion_t){0};
}

static void sent(unsigned id, uint32_t ms)
{
    HubTx_t *f = find_tx(id);
    assert(f && f->token);
    input.done = (HubCompletion_t){.gen = f->gen, .sent = true, .ms = ms, .token = f->token};
}

static void schedule(void)
{
    init(0);
    unsigned hb = 0U, pos = 0U, step = 0U, feedback = 0U;
    for (unsigned i = 0; i < 200U; ++i) {
        report(1U, MOTION_CAN_STATE_IDLE, i*5U);
        if (!(i & 1U)) { report(2U, MOTION_CAN_STATE_IDLE, i*5U); }
        feedback += input.rx_count;
        tick(i*5U, HUB_CMD_NONE, 0U);
        assert(!find_tx(0x202U) && !find_tx(0x401U));
        hb += find_tx(0x700U) != NULL;
    }
    assert(hb == 10U && feedback + hb == 310U);
    hub.phase = HUB_RUN;
    hub.state = MOTION_CAN_STATE_OP_ENABLED;
    hub.axis[0].active = hub.axis[1].active = true;
    for (unsigned i = 0; i < 200U; ++i) {
        uint32_t now = 1000U + 5U*i;
        report(1U, MOTION_CAN_STATE_OP_ENABLED, now);
        if (!(i & 1U)) { report(2U, MOTION_CAN_STATE_OP_ENABLED, now); }
        tick(now, i ? HUB_CMD_NONE : HUB_CMD_MOVE, 2U);
        assert(find_tx(0x401U));
        pos++;
        assert((find_tx(0x700U) != NULL) == (i%20U == 1U));
        assert((find_tx(0x202U) != NULL) == !(i & 1U));
        if (!(i & 1U)) {
            MotionCan_StepperCmdFrame_t cmd;
            assert(MotionCan_DecodeStepperCmd(find_tx(0x202U)->data, 8U, &cmd) == MOTION_CAN_OK);
            assert(cmd.mode == MOTION_CAN_STEPPER_MODE_ABS && cmd.target_pos_001mm == 24000U);
            assert(cmd.max_freq_hz == 5000U && cmd.seq == (step & 15U));
            step++;
        }
    }
    assert(pos + step + hb + feedback == 610U);
    for (unsigned phase = 0U; phase < 20U; ++phase) {
        init(phase);
        hub.axis[0].active = true;
        hub.phase = HUB_RUN;
        for (unsigned delay = 0; ; delay += 5U) {
            assert(delay <= 20U);
            report(1U, MOTION_CAN_STATE_OP_ENABLED, delay);
            report(2U, MOTION_CAN_STATE_IDLE, delay);
            unsigned slot = hub.phase_tick;
            tick(delay, delay ? HUB_CMD_NONE : HUB_CMD_HOME, 2U);
            assert(find_tx(0x401U) && !find_tx(0x202U));
            if (find_tx(0x302U)) {
                assert((slot & 1U) && slot != 1U && find_tx(0x302U)->data[0] == MOTION_CAN_CTRL_HOMING);
                sent(0x302U, delay + 1U);
                report(2U, MOTION_CAN_STATE_HOMING, delay + 3U);
                tick(delay + 5U, HUB_CMD_NONE, 0U);
                assert(hub.axis[1].homing && find_tx(0x401U));
                report(1U, MOTION_CAN_STATE_OP_ENABLED, delay + 30U);
                tick(delay + 30U, HUB_CMD_NONE, 0U);
                tick(delay + 53U, HUB_CMD_NONE, 0U);
                assert(find_tx(0x401U));
                tick(delay + 54U, HUB_CMD_NONE, 0U);
                assert(find_tx(0U) && !find_tx(0x401U) && hub.first_fault == MOTION_CAN_FAULT_CAN_WDG_TIMEOUT);
                break;
            }
        }
    }
}

static void deadlines(void)
{
    const uint32_t ages[] = {40U, 41U, 51U};
    for (unsigned i = 0; i < 3U; ++i) {
        init(3U);
        report(2U, MOTION_CAN_STATE_IDLE, 55U);
        tick(55U, HUB_CMD_ENABLE, 2U);
        sent(0x302U, 56U);
        report(2U, MOTION_CAN_STATE_IDLE, 56U);
        tick(60U, HUB_CMD_NONE, 0U);
        assert(hub.phase == HUB_WAIT_OP && hub.sent_ms == 56U);
        report(2U, MOTION_CAN_STATE_OP_ENABLED, 55U + ages[i]);
        tick(55U + ages[i], HUB_CMD_NONE, 0U);
        assert(hub.axis[1].active == (i == 0U));
        assert((find_tx(0U) != NULL) == (i != 0U));
        init(3U);
        report(2U, MOTION_CAN_STATE_IDLE, 0U);
        tick(0U, HUB_CMD_ENABLE, 2U);
        report(2U, MOTION_CAN_STATE_IDLE, 10U);
        tick(10U, HUB_CMD_NONE, 0U);
        assert(!hub.axis[1].active && hub.phase == HUB_ENABLE_TX);
        input.done = (HubCompletion_t){.token = hub.token, .sent = true, .ms = ages[i]};
        report(2U, MOTION_CAN_STATE_OP_ENABLED, ages[i] - 1U);
        tick(ages[i], HUB_CMD_NONE, 0U);
        assert(!hub.axis[1].active && find_tx(0U) && output.result == HUB_TIMEOUT);
    }
    for (unsigned node = 1; node <= 2; ++node) {
        init(3U);
        hub.phase = HUB_RUN;
        hub.axis[0].active = hub.axis[1].active = true;
        tick(0U, HUB_CMD_DISABLE, node);
        assert(find_tx(0x300U + node) && !find_tx(0U));
        sent(0x300U + node, 1U);
        report(node, MOTION_CAN_STATE_IDLE, 4U);
        tick(5U, HUB_CMD_NONE, 0U);
        assert(!hub.axis[node-1U].active && hub.axis[2U-node].active);
        assert(find_tx(node == 1U ? 0x202U : 0x401U));
    }
}

static void resets(void)
{
    for (unsigned first = 1U; first <= 2U; ++first) {
        init(2U);
        input.safety_latch = true;
        input.fault_gen = 1U;
        tick(0U, HUB_CMD_NONE, 0U);
        tick(5U, HUB_CMD_CLEAR, 1U);
        sent(0U, 6U);
        tick(10U, HUB_CMD_NONE, 0U);
        tick(15U, HUB_CMD_RESET, first);
        sent(0x300U + first, 16U);
        report(first, MOTION_CAN_STATE_IDLE, 18U);
        tick(20U, HUB_CMD_NONE, 0U);
        assert(hub.reset_mask == (1U << (2U-first)));
        unsigned heartbeats = 0U;
        for (unsigned now = 25U; now <= 400U; now += 5U) {
            report(first, MOTION_CAN_STATE_IDLE, now);
            tick(now, HUB_CMD_NONE, 0U);
            assert(!find_tx(0x202U) && !find_tx(0x401U));
            heartbeats += find_tx(0x700U) != NULL;
        }
        assert(heartbeats == 4U);
        tick(405U, HUB_CMD_RESET, 3U-first);
        sent(0x303U-first, 406U);
        input.tx_quiet = false;
        report(3U-first, MOTION_CAN_STATE_IDLE, 409U);
        tick(410U, HUB_CMD_NONE, 0U);
        assert(hub.phase == HUB_UNLOCK_QUIET && !output.release_latch);
        hub.phase_tick = 1U;
        tick(415U, HUB_CMD_NONE, 0U);
        assert(output.count == 0U && !output.release_latch);
        input.tx_quiet = true;
        tick(460U, HUB_CMD_NONE, 0U);
        assert(output.release_latch && hub.state == MOTION_CAN_STATE_FAULT_LATCHED);
        HubMaster_ReleaseConfirmed(&hub, 0U);
        assert(hub.state == MOTION_CAN_STATE_FAULT_LATCHED);
        HubMaster_ReleaseConfirmed(&hub, 1U);
        assert(hub.state == MOTION_CAN_STATE_IDLE);
    }
}

static void stop_timeout(void)
{
    for (unsigned requested = 0; requested <= 1U; ++requested) {
        init(3U);
        hub.phase = HUB_RUN;
        hub.axis[0].active = hub.axis[1].active = true;
        tick(0U, requested ? HUB_CMD_DISABLE : HUB_CMD_NONE, 2U);
        if (requested) { sent(0x302U, 1U); }
        report(2U, requested ? MOTION_CAN_STATE_HOMING : MOTION_CAN_STATE_QUICK_STOP, 4U);
        tick(5U, HUB_CMD_NONE, 0U);
        assert(hub.axis[1].active && hub.axis[1].stopping && !find_tx(0x202U));
        report(1U, MOTION_CAN_STATE_OP_ENABLED, 30U);
        tick(30U, HUB_CMD_NONE, 0U);
        tick(55U, HUB_CMD_NONE, 0U);
        assert(!find_tx(0x401U) && find_tx(0U) && hub.state == MOTION_CAN_STATE_FAULT_LATCHED);
    }
    init(3U);
    hub.phase = HUB_RUN;
    hub.axis[1].active = hub.axis[1].homing = true;
    report(1U, MOTION_CAN_STATE_IDLE, 0U);
    tick(0U, HUB_CMD_ENABLE, 1U);
    assert(hub.phase == HUB_MODE_TX);
    report(2U, MOTION_CAN_STATE_IDLE, 5U);
    tick(5U, HUB_CMD_NONE, 0U);
    assert(!output.cancel_ordinary && hub.phase == HUB_MODE_TX && !hub.axis[1].active);
    init(3U);
    hub.axis[0].active = hub.axis[1].active = true;
    hub.phase = HUB_ENABLE_TX;
    hub.manage_node = 1U;
    hub.axis[0].last_seq_advance_ms = hub.axis[1].last_seq_advance_ms = 30U;
    tick(40U, HUB_CMD_NONE, 0U);
    assert(hub.phase == HUB_DISABLE_TX && hub.axis[1].awaiting_stop);
    sent(0U, 41U);
    report(1U, MOTION_CAN_STATE_IDLE, 44U);
    tick(45U, HUB_CMD_NONE, 0U);
    assert(!hub.axis[0].awaiting_stop && hub.axis[1].awaiting_stop);
    tick(81U, HUB_CMD_NONE, 0U);
    assert(find_tx(0U) && hub.state == MOTION_CAN_STATE_FAULT_LATCHED);
    init(3U);
    hub.phase = HUB_DISABLE_TX;
    hub.token = 1U;
    for (unsigned ms = 5U; ms < 200U; ms += 5U) {
        input.done = (HubCompletion_t){.token = hub.token, .ms = ms, .sent = false};
        tick(ms, HUB_CMD_NONE, 0U);
        assert(find_tx(0U) && find_tx(0U)->data[0] == MOTION_CAN_ESTOP_SAFE_DISABLE);
    }
    tick(200U, HUB_CMD_NONE, 0U);
    assert(hub.state == MOTION_CAN_STATE_FAULT_LATCHED && find_tx(0U)->data[0] == MOTION_CAN_ESTOP_LATCH);
    init(3U);
    input.safety_latch = true;
    hub.state = MOTION_CAN_STATE_FAULT_LATCHED;
    hub.phase = HUB_UNLOCK_QUIET;
    hub.axis[0].online = hub.axis[1].online = true;
    hub.axis[1].last_rx_ms = hub.start_ms = 200U;
    tick(201U, HUB_CMD_NONE, 0U);
    assert(!output.release_latch && hub.reset_mask == 1U);
}

static void cold_and_pending(void)
{
    for (unsigned node = 1U; node <= 2U; ++node) {
        init(0U);
        report(node, node == 1U ? MOTION_CAN_STATE_OP_ENABLED : MOTION_CAN_STATE_HOMING, 0U);
        tick(0U, HUB_CMD_NONE, 0U);
        assert(find_tx(0U) && find_tx(0U)->data[0] == MOTION_CAN_ESTOP_SAFE_DISABLE);
        sent(0U, 1U);
        tick(5U, HUB_CMD_NONE, 0U);
        assert(hub.axis[node-1U].awaiting_stop);
        tick(50U, HUB_CMD_NONE, 0U);
        assert(!find_tx(0U));
        tick(55U, HUB_CMD_NONE, 0U);
        assert(find_tx(0U) && find_tx(0U)->data[0] == MOTION_CAN_ESTOP_LATCH);
    }
    init(2U);
    hub.phase = HUB_RUN;
    hub.axis[0].active = hub.axis[1].active = hub.axis[1].homing = true;
    tick(0U, HUB_CMD_DISABLE, 1U);
    assert(hub.pending.kind == HUB_CMD_DISABLE);
    report(2U, MOTION_CAN_STATE_IDLE, 5U);
    tick(5U, HUB_CMD_NONE, 0U);
    assert(find_tx(0x301U) && find_tx(0x301U)->data[0] == MOTION_CAN_CTRL_DISABLE);
    assert(!find_tx(0x401U) && !output.cancel_ordinary);
}

static void stop_interleavings(void)
{
    for (unsigned node = 1U; node <= 2U; ++node) {
        for (unsigned ack = 0U; ack <= 1U; ++ack) {
            init(3U);
            tick(0U, HUB_CMD_DISABLE, node);
            sent(0x300U + node, 1U);
            report(node, node == 1U ? MOTION_CAN_STATE_OP_ENABLED : MOTION_CAN_STATE_HOMING, 4U);
            tick(5U, HUB_CMD_NONE, 0U);
            assert(hub.axis[node-1U].awaiting_stop && !hub.axis[node-1U].active);
            if (ack) { report(node, MOTION_CAN_STATE_IDLE, 9U); }
            for (unsigned t = 10U; t <= 50U; t += 5U) {
                tick(t, HUB_CMD_NONE, 0U);
                assert(!find_tx(0U) && !find_tx(0x401U) && !find_tx(0x202U));
            }
            tick(55U, HUB_CMD_NONE, 0U);
            if (ack) { assert(!find_tx(0U) && !hub.axis[node-1U].awaiting_stop); }
            else { assert(find_tx(0U) && find_tx(0U)->data[0] == MOTION_CAN_ESTOP_LATCH); }
        }
    }
    for (unsigned stale = 0; stale < 3U; ++stale) {
        init(3U);
        hub.phase = HUB_RUN;
        hub.axis[0].active = hub.axis[1].active = hub.axis[1].homing = true;
        hub.cmd_epoch = 7U;
        report(2U, MOTION_CAN_STATE_IDLE, 5U);
        input.now_ms = 5U;
        input.cmd = (HubCommand_t){.kind = HUB_CMD_DISABLE, .node = 1U, .epoch = stale == 1U ? 6U : 7U};
        if (stale == 2U) { input.fault_gen++; input.safety_latch = true; }
        HubMaster_Step5ms(&hub, &input, &output);
        if (stale) { assert(!find_tx(0x301U)); }
        else {
            assert(find_tx(0x301U) && find_tx(0x301U)->data[0] == MOTION_CAN_CTRL_DISABLE);
            assert(!find_tx(0x401U) && !output.cancel_ordinary);
        }
    }
}

static void early_activity(void)
{
    for (unsigned home = 0U; home <= 1U; ++home) {
        for (unsigned advance = 0U; advance <= 1U; ++advance) {
            const MotionCan_State_t state = home ? MOTION_CAN_STATE_HOMING : MOTION_CAN_STATE_OP_ENABLED;
            init(3U);
            report(2U, MOTION_CAN_STATE_IDLE, 0U);
            tick(0U, home ? HUB_CMD_HOME : HUB_CMD_ENABLE, 2U);
            sent(0x302U, 4U);
            report(2U, state, 4U);
            tick(5U, HUB_CMD_NONE, 0U);
            assert(hub.axis[1].awaiting_stop && !hub.axis[1].active && !find_tx(0x202U));
            if (!advance) { --seq[1]; }
            report(2U, state, 9U);
            tick(10U, HUB_CMD_NONE, 0U);
            assert(hub.axis[1].active == (advance != 0U));
            assert(hub.axis[1].awaiting_stop == (advance == 0U));
            for (unsigned ms = 15U; ms <= 50U; ms += 5U) {
                tick(ms, HUB_CMD_NONE, 0U);
                assert(!find_tx(0U) || find_tx(0U)->data[0] == MOTION_CAN_ESTOP_SAFE_DISABLE);
            }
            tick(55U, HUB_CMD_NONE, 0U);
            if (advance) {
                assert(!find_tx(0U));
                tick(60U, HUB_CMD_NONE, 0U);
            }
            assert(find_tx(0U) && find_tx(0U)->data[0] == MOTION_CAN_ESTOP_LATCH);
        }
    }
}

static void frozen_at_completion(void)
{
    for (unsigned node = 1U; node <= 2U; ++node) {
        for (unsigned idle = 0U; idle <= 1U; ++idle) {
            init(3U);
            hub.phase = HUB_RUN;
            hub.axis[node-1U].active = true;
            report(node, MOTION_CAN_STATE_OP_ENABLED, 0U);
            tick(0U, HUB_CMD_DISABLE, node);
            sent(0x300U + node, 4U);
            MotionCan_State_t state = idle ? MOTION_CAN_STATE_IDLE : MOTION_CAN_STATE_OP_ENABLED;
            report(node, state, 4U);
            for (unsigned now = 5U; now <= 50U; now += 5U) {
                if (now == 50U) { --seq[node-1U]; report(node, state, 49U); }
                tick(now, HUB_CMD_NONE, 0U);
                assert(hub.phase == HUB_WAIT_OFF && hub.axis[node-1U].last_seq_advance_ms == 4U);
                assert(!find_tx(0U) && !find_tx(0x401U) && !find_tx(0x202U));
            }
            tick(55U, HUB_CMD_NONE, 0U);
            assert(find_tx(0U) && find_tx(0U)->data[0] == MOTION_CAN_ESTOP_LATCH);
        }
    }
}

int main(void)
{
    frozen_at_completion();
    early_activity();
    stop_interleavings();
    cold_and_pending();
    stop_timeout();
    schedule();
    deadlines();
    resets();
    puts("[PASS] dual schedule, per-axis watchdogs, deadlines and two reset orders");
    return 0;
}
