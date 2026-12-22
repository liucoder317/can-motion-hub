#include "bsp_can_g0_core.h"
#include "hub_master.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static CanCore_t core;
static CanTxSnapshot_t hw;
static CanPort_t port;
static uint8_t aborts, writes, psr_reads;
static uint32_t psr;
static bool inject, fail_submit;
static uint8_t ram[3][8];
static unsigned groups;
#define RUN(fn) do { fn(); ++groups; puts("[PASS] " #fn); } while (0)

static CanTxSnapshot_t sample(void *ctx)
{
    (void)ctx;
    return hw;
}

static uint32_t read_status(void *ctx, uint32_t *ecr)
{
    (void)ctx;
    ++psr_reads;
    *ecr = 0x052AU;
    const uint32_t value = psr;
    psr |= 7U;
    return value;
}

static bool cancel(void *ctx, uint8_t mask)
{
    (void)ctx;
    assert(mask && !(mask & ~hw.brp));
    aborts |= mask;
    return true;
}

static uint8_t submit(void *ctx, const CanRequest_t *tx)
{
    (void)ctx;
    if (fail_submit) { return 0U; }
    const unsigned index = (hw.fqs >> 16U) & 3U;
    assert(index < 3U && !(hw.fqs & (1UL << 21U)));
    const uint8_t bit = (uint8_t)(1U << index);
    assert(((hw.brp | hw.bar) & bit) == 0U);
    ram[index][0] = tx->data[0];
    if (inject)
    {
        inject = false;
        CanCore_Trip(&core, 2U);
        CanCore_Service(&core, &port);
        assert(writes == 0U); /* 嵌套调用不能写入同一槽 */
    }
    memcpy(&ram[index][1], &tx->data[1], tx->dlc - 1U);
    ++writes;
    hw.bto &= (uint8_t)~bit;
    hw.bcf &= (uint8_t)~bit;
    hw.bar |= bit;
    return bit;
}

static void reset(void)
{
    CanCore_Init(&core);
    port = (CanPort_t){.sample_tx = sample, .submit = submit, .abort = cancel};
    hw = (CanTxSnapshot_t){0};
    aborts = writes = psr_reads = 0U;
    inject = fail_submit = false;
    psr = 0U;
}

static void scanned(unsigned next)
{
    hw.brp |= hw.bar;
    hw.bar = 0U;
    hw.fqs = next << 16U; /* TFFL 始终为零 */
    if (hw.brp == 7U) { hw.fqs |= 1UL << 21U; }
}

static bool send(uint16_t id, uint8_t cmd, uint32_t gen)
{
    const uint8_t bytes[8] = {cmd, 0x10U, 0xABU};
    const CanRequest_t req = {.id = id, .dlc = (id == 0U || id == 0x700U) ? 2U : 8U,
                              .data = bytes, .gen = gen, .token = 17U};
    return CanCore_TrySend(&core, &port, &req);
}

static void stepper_management(void)
{
    for (unsigned i = 0; i < 2U; ++i) {
        reset();
        assert(send(i ? 0x202U : 0x401U, 0U, 0U));
        scanned(1U);
        assert(send(0x301U + i, MOTION_CAN_CTRL_DISABLE, 0U));
        assert(aborts == 1U && core.tx_slots[0].retired);
        hw.bar = 0U;
        hw.bto = 2U;
        hw.fqs = 2U << 16U;
        CanCore_Service(&core, &port);
        assert(!send(0x301U + i, MOTION_CAN_CTRL_ENABLE, 0U));
        hw.brp = 0U;
        hw.bcf = 1U;
        CanCore_Service(&core, &port);
        assert(send(0x301U + i, MOTION_CAN_CTRL_ENABLE, 0U));
    }
    reset();
    assert(!send(0x301U, MOTION_CAN_CTRL_HOMING, 0U));
    assert(send(0x302U, MOTION_CAN_CTRL_HOMING, 0U));
    reset();
    core.safety_latch = true;
    assert(!send(0x302U, MOTION_CAN_CTRL_HOMING, 0U));
    assert(!send(0x202U, 0U, 0U) && !send(0x401U, 0U, 0U));
    assert(send(0x700U, MOTION_CAN_STATE_FAULT_LATCHED, 0U));
    assert(!CanCore_Release(&core, 0U));
    hw.bar = 0U;
    hw.bto = 1U;
    CanCore_Service(&core, &port);
    assert(CanCore_Release(&core, 0U));
}

static void slots_and_abort(void)
{
    reset();
    assert(CanCore_Free(&core) == 3U);
    assert(send(0x401U, 7U, 0U));
    assert(!send(0x700U, 1U, 0U)); /* scan 尚未推进写指针 */
    scanned(1U);
    assert(!send(0x401U, 8U, 0U));
    assert(CanCore_Free(&core) == 2U);
    assert(send(0x700U, 1U, 0U));
    scanned(2U);
    assert(!send(0x202U, 0U, 0U) && !send(0x301U, 6U, 0U));
    assert(CanCore_Free(&core) == 1U && core.tx_normal_throttled_cnt == 3U);
    CanCore_Trip(&core, 1U);
    CanCore_Service(&core, &port);
    scanned(0U);
    assert(aborts == 3U && writes == 3U && CanCore_Free(&core) == 0U);
    assert(ram[2][0] == 1U && ram[2][1] == 1U);
    CanCore_Trip(&core, 2U);
    CanCore_Service(&core, &port);
    assert(aborts == 3U && core.estop_requested_cnt == 2U && core.estop_enqueued_cnt == 1U);
    hw.bto = 5U;
    hw.bcf = 7U;
    hw.brp = 0U;
    hw.fqs = 0U;
    CanCore_Service(&core, &port);
    CanCore_Service(&core, &port);
    assert(CanCore_Free(&core) == 3U && core.estop_tx_completed_cnt == 1U);
    assert(!send(0x401U, 1U, core.fault_gen) && !send(0x301U, 1U, core.fault_gen));
    assert(!CanCore_Release(&core, 0U));
    assert(CanCore_Release(&core, core.fault_gen));
    assert(!send(0x401U, 1U, 0U));
}

static void management_and_safety(void)
{
    reset();
    assert(send(0x301U, 6U, 0U));
    scanned(1U);
    assert(!send(0x301U, 1U, 0U));
    hw.brp = 0U;
    hw.bto = 1U;
    assert(send(0x301U, 1U, 0U));
    assert(core.done.token == 17U && core.done.sent);
    scanned(2U);
    CanCore_CancelOrdinary(&core);
    CanCore_Service(&core, &port);
    assert(aborts == 2U && !send(0U, 2U, 0U));
    hw.brp = 0U;
    hw.bcf = 2U;
    assert(send(0U, 2U, 0U));
    assert(!core.done.sent);
    scanned(0U);
    CanCore_Trip(&core, 1U);
    CanCore_Service(&core, &port);
    assert(aborts == 6U && core.estop_tx_pending && writes == 3U);
    hw.brp = 0U;
    hw.bcf |= 4U;
    CanCore_Service(&core, &port);
    assert(writes == 4U && ram[0][0] == 1U);
}

static void preemption_and_scan(void)
{
    reset();
    inject = true;
    assert(send(0x401U, 10U, 0U));
    assert(writes == 1U && core.safety_latch);
    assert(!send(0x700U, 0U, 0U));
    scanned(1U);
    CanCore_Service(&core, &port);
    assert(aborts == 1U && writes == 2U && ram[0][0] == 10U && ram[0][2] == 0xABU);
    assert(ram[1][0] == 1U && ram[1][1] == 2U);
    reset();
    hw.fqs = 3UL << 16U;
    assert(!send(0x401U, 0U, 0U));
    hw.fqs = 1UL << 21U;
    assert(!send(0x401U, 0U, 0U));
    hw.fqs = 0U;
    fail_submit = true;
    assert(!send(0x401U, 1U, 0U) && CanCore_Free(&core) == 3U);
    fail_submit = false;
    assert(send(0x401U, 1U, 0U));
    hw.bto = 1U; /* 扫描未接纳时不能误用前一次完成位 */
    CanCore_Service(&core, &port);
    assert(CanCore_Free(&core) == 2U);
}

static void urgent_retry(void)
{
    reset();
    hw.brp = 7U;
    hw.fqs = 1UL << 21U;
    CanCore_Trip(&core, 0U);
    CanCore_Service(&core, &port);
    assert(core.estop_tx_pending && !writes && !aborts && CanCore_Free(&core) == 0U);
    CanCore_AbortTimeout(&core);
    assert(core.estop_abort_timeout_cnt == 1U && core.estop_tx_pending);
    hw.brp = 0U;
    hw.fqs = 0U;
    CanCore_Service(&core, &port);
    assert(core.estop_enqueued_cnt == 1U && core.estop_tx_completed_cnt == 0U);
    hw.bar = 0U;
    hw.bcf = 1U;
    CanCore_Service(&core, &port);
    assert(core.estop_enqueued_cnt == 2U && core.estop_tx_completed_cnt == 0U);
}

static void disconnect_during_enable(void)
{
    reset();
    HubMaster_t h;
    HubMaster_Init(&h, false);
    HubRx_t fb = {.id = 0x181U, .dlc = 8U, .data = {MOTION_CAN_STATE_IDLE}};
    HubInput_t input = {.rx = &fb, .rx_count = 1U, .cmd = {.node = 1U, .kind = HUB_CMD_ENABLE}};
    HubOutput_t output;
    HubMaster_Step5ms(&h, &input, &output);
    const HubTx_t *frame = &output.tx[0];
    assert(frame->id == 0x301U && frame->data[0] == 6U);
    CanRequest_t req = {.id = frame->id, .dlc = frame->dlc, .data = frame->data, .token = frame->token};
    assert(CanCore_TrySend(&core, &port, &req));
    hw.bar = 0U;
    hw.bto = 1U;
    CanCore_Service(&core, &port);
    input.done = (HubCompletion_t){.ms = 2U, .token = core.done.token, .sent = core.done.sent};
    input.cmd.kind = HUB_CMD_NONE;
    input.now_ms = fb.rx_tick_ms = 55U;
    fb.data[0] += 16U;
    HubMaster_Step5ms(&h, &input, &output);
    assert(frame->id == 0x301U && frame->data[0] == 1U);
    req.token = frame->token;
    assert(CanCore_TrySend(&core, &port, &req));
    scanned(1U);
    input.rx_count = 0U;
    input.now_ms = 95U;
    HubMaster_Step5ms(&h, &input, &output);
    assert(output.cancel_ordinary && frame->id == 0U && frame->data[0] == 2U);
    CanCore_CancelOrdinary(&core);
    req = (CanRequest_t){.id = frame->id, .dlc = frame->dlc, .data = frame->data, .token = frame->token};
    assert(!CanCore_TrySend(&core, &port, &req) && aborts == 1U);
    input.done = (HubCompletion_t){.ms = 95U, .token = frame->token, .sent = false};
    input.now_ms = 100U;
    HubMaster_Step5ms(&h, &input, &output);
    assert(frame->id == 0U && frame->data[0] == 2U && frame->token != req.token);
    hw.brp = 0U;
    hw.bcf = 1U;
    req.token = frame->token;
    assert(CanCore_TrySend(&core, &port, &req));
    assert(!core.done.sent && core.tx_slots[0].kind == CAN_SLOT_EMPTY && ram[1][0] == 2U);
}

static void recovery_paths(void)
{
    for (unsigned stuck = 0U; stuck < 2U; ++stuck)
    {
        reset();
        uint32_t t = UINT32_MAX - 100U;
        assert(send(0x301U, 1U, 0U));
        scanned(1U);
        psr = 0x85U;
        CanCore_SampleErrorCounters(&core, read_status, NULL, t);
        assert(psr_reads == 1U && core.last_lec == 5U && core.tec == 42U && core.rec == 5U);
        assert(core.bo == CAN_BO_ENTER && core.fault_gen == 1U && core.safety_latch);
        CanCore_Service(&core, &port);
        assert(aborts == 1U && writes == 1U && !CanCore_Release(&core, 1U));
        CanCore_SampleErrorCounters(&core, read_status, NULL, t + 1U);
        assert(core.last_lec == 5U && core.fault_gen == 1U && core.bus_off_cnt == 1U);
        assert(CanCore_PollRecovery(&core, t + 200U) == CAN_RECOVER_WAIT && core.bo == CAN_BO_BACKOFF);
        if (!stuck)
        {
            hw.brp = 0U;
            hw.bcf = 1U;
            CanCore_Service(&core, &port);
        }
        assert(CanCore_PollRecovery(&core, t + 201U) == (stuck ? CAN_RECOVER_RESET : CAN_RECOVER_CLEAR_INIT));
        assert(core.bo == CAN_BO_RECOVERING);
        if (stuck) { hw = (CanTxSnapshot_t){0}; }
        CanCore_RecoveryStarted(&core);
        CanCore_Service(&core, &port);
        assert(writes == 1U && !send(0x301U, 1U, 0U));
        psr = 7U;
        CanCore_SampleErrorCounters(&core, read_status, NULL, t + 205U);
        assert(core.bo == CAN_LINK_RECOVERED && core.safety_latch && CanCore_Free(&core) == 3U);
        CanCore_Service(&core, &port);
        assert(writes == 2U && core.estop_enqueued_cnt == 1U);
        assert(!send(0x301U, 1U, 0U) && !send(0U, 2U, 1U));
    }
}

int main(void)
{
    RUN(stepper_management);
    RUN(slots_and_abort);
    RUN(management_and_safety);
    RUN(preemption_and_scan);
    RUN(urgent_retry);
    RUN(disconnect_during_enable);
    RUN(recovery_paths);
    printf("[PASS] queue %u groups\n", groups);
    return 0;
}
