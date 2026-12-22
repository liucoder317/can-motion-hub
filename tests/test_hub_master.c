#include "hub_master.h"

#include <assert.h>
#include <stdio.h>

/* 仅替换串口寄存器及中断原语，收行、优先行和代次随固件一起编译。 */
#define BSP_UART_G0_HOST_TEST
static struct { uint32_t RQR, ICR, CR1, ISR, RDR, TDR; } uart;
#define USART1 (&uart)
#define USART_RQR_RXFRQ 1U
#define USART_ICR_ORECF 1U
#define USART_ICR_NECF 2U
#define USART_ICR_FECF 4U
#define USART_ICR_PECF 8U
#define USART_ISR_ORE 1U
#define USART_ISR_NE 2U
#define USART_ISR_FE 4U
#define USART_ISR_PE 8U
#define USART_ISR_RXNE_RXFNE 16U
#define USART_ISR_TXE_TXFNF 32U
#define USART_CR1_RXNEIE_RXFNEIE 1U
#define USART_CR1_TXEIE_TXFNFIE 2U
#define NVIC_ClearPendingIRQ(irq) ((void)0)
#define NVIC_EnableIRQ(irq) ((void)0)
#define __get_PRIMASK() 0U
#define __set_PRIMASK(mask) ((void)(mask))
#define __disable_irq() ((void)0)
#define __DMB() ((void)0)
#include "bsp_uart_g0.c"

#include "test_master_cli.h"
#include "master_tasks.c"
static HubInput_t in;
static HubOutput_t out;
static HubRx_t rx[2];
static unsigned groups;
#define RUN(fn) do { fn(); ++groups; puts("[PASS] " #fn); } while (0)

static void init(bool dual)
{
    HubMaster_Init(&hub, dual);
    in = (HubInput_t){.tx_quiet = true, .rx = rx};
}

static void feedback(uint32_t ms, uint8_t seq, MotionCan_State_t state, int16_t pos, MotionCan_FaultCode_t fault)
{
    const MotionCan_FocFeedbackFrame_t fb = {.state = state, .seq = seq, .pos_mrad = pos, .fault_code = fault};
    rx[0] = (HubRx_t){.id = 0x181U, .rx_tick_ms = ms, .gen = in.fault_gen};
    assert(MotionCan_EncodeFocFeedback(&fb, rx[0].data, &rx[0].dlc) == MOTION_CAN_OK);
    in.rx_count = 1U;
}

static void step(uint32_t now, HubCommandKind_t kind)
{
    in.now_ms = now;
    in.cmd.kind = kind;
    in.cmd.node = 1U;
    in.cmd.epoch = hub.cmd_epoch;
    HubMaster_Step5ms(&hub, &in, &out);
    in.rx_count = 0U;
    in.done = (HubCompletion_t){0};
}

static const HubTx_t *find(uint16_t id)
{
    for (unsigned i = 0U; i < out.count; ++i)
    {
        if (out.tx[i].id == id) { return &out.tx[i]; }
    }
    return NULL;
}

static const HubTx_t *expect(uint16_t id, uint8_t byte0)
{
    const HubTx_t *tx = find(id);
    assert(tx && tx->data[0] == byte0 && tx->gen == hub.fault_gen);
    assert(tx->dlc == ((id == 0U || id == 0x700U) ? 2U : 8U));
    return tx;
}

static void completed(const HubTx_t *tx, uint32_t ms)
{
    assert(tx->token != 0U);
    in.done = (HubCompletion_t){.token = tx->token, .gen = tx->gen, .ms = ms, .sent = true};
}

static void enabling(uint32_t t, bool dual)
{
    init(dual);
    if (dual) { hub.phase_tick = 19U; }
    feedback(t, 14U, MOTION_CAN_STATE_IDLE, 10, MOTION_CAN_FAULT_NONE);
    step(t, HUB_CMD_ENABLE);
    const HubTx_t *mode = expect(0x301U, 6U);
    assert(mode->data[1] == 5U);
    completed(mode, t + 5U);
    if (dual) { hub.phase_tick = 1U; }
    step(t + 5U, HUB_CMD_NONE);
    expect(0x700U, MOTION_CAN_STATE_IDLE);
    feedback(t + 54U, 15U, MOTION_CAN_STATE_IDLE, 123, MOTION_CAN_FAULT_NONE);
    step(t + 54U, HUB_CMD_NONE);
    assert(!find(0x301U) && !find(0x401U));
    step(t + 55U, HUB_CMD_NONE);
    completed(expect(0x301U, 1U), t + 56U);
}

static void running(uint32_t t, bool dual)
{
    enabling(t, dual);
    feedback(t + 60U, 0U, MOTION_CAN_STATE_OP_ENABLED, -1234, MOTION_CAN_FAULT_NONE);
    step(t + 60U, HUB_CMD_NONE);
    const HubTx_t *tx = expect(0x401U, 0U);
    MotionCan_PosCmdFrame_t cmd;
    assert(MotionCan_DecodePosCmd(tx->data, tx->dlc, &cmd) == MOTION_CAN_OK);
    assert(cmd.target_pos_mrad == -1234 && hub.state == MOTION_CAN_STATE_OP_ENABLED);
}

static void cold_start_and_fences(void)
{
    init(false);
    step(0U, HUB_CMD_ENABLE);
    assert(!find(0x301U) && hub.state == MOTION_CAN_STATE_IDLE);
    feedback(1U, 0U, MOTION_CAN_STATE_IDLE, 0, MOTION_CAN_FAULT_NONE);
    step(1U, HUB_CMD_NONE);
    step(202U, HUB_CMD_ENABLE);
    assert(!hub.axis[0].online && !find(0x301U));
    feedback(203U, 1U, MOTION_CAN_STATE_IDLE, 0, MOTION_CAN_FAULT_NONE);
    step(203U, HUB_CMD_ENABLE);
    HubTx_t mode = *expect(0x301U, 6U);
    completed(&mode, 205U);
    ++in.done.token;
    step(225U, HUB_CMD_NONE);
    assert(!find(0x301U));
    completed(&mode, 236U);
    step(307U, HUB_CMD_NONE);
    assert(!find(0x301U)); /* 缺少模式提交后的有效反馈 */
    feedback(308U, 2U, MOTION_CAN_STATE_IDLE, 30000, MOTION_CAN_FAULT_NONE);
    step(308U, HUB_CMD_NONE);
    completed(expect(0x301U, 1U), 309U);
    feedback(307U, 3U, MOTION_CAN_STATE_OP_ENABLED, 10, MOTION_CAN_FAULT_NONE);
    step(310U, HUB_CMD_NONE);
    assert(!find(0x401U));
    running(UINT32_MAX - 37U, false);
}

static void enable_timeout_and_unexpected_op(void)
{
    enabling(0U, false);
    step(94U, HUB_CMD_NONE);
    assert(!find(0U) && !find(0x401U));
    step(95U, HUB_CMD_NONE);
    assert(out.cancel_ordinary && hub.warning_latched);
    completed(expect(0U, 2U), 96U);
    feedback(97U, 0U, MOTION_CAN_STATE_IDLE, 0, MOTION_CAN_FAULT_NONE);
    step(100U, HUB_CMD_NONE);
    assert(!find(0x401U) && hub.state == MOTION_CAN_STATE_IDLE);
    enabling(0U, false);
    feedback(96U, 0U, MOTION_CAN_STATE_OP_ENABLED, 100, MOTION_CAN_FAULT_NONE);
    step(96U, HUB_CMD_NONE);
    expect(0U, 2U);
    assert(!find(0x401U));
    init(false);
    feedback(0U, 5U, MOTION_CAN_STATE_OP_ENABLED, 100, MOTION_CAN_FAULT_NONE);
    step(0U, HUB_CMD_ENABLE);
    expect(0U, 2U);
    assert(hub.warning_latched && !find(0x301U));
}

static void position_guards(void)
{
    const int16_t bad[] = {INT16_MIN, -32767, -30001, 30001, INT16_MAX};
    for (unsigned i = 0U; i < sizeof(bad) / sizeof(bad[0]); ++i)
    {
        init(false);
        feedback(1U, 0U, MOTION_CAN_STATE_IDLE, bad[i], MOTION_CAN_FAULT_NONE);
        step(1U, HUB_CMD_ENABLE);
        assert(!find(0x301U));
        enabling(0U, false);
        feedback(60U, 0U, MOTION_CAN_STATE_OP_ENABLED, bad[i], MOTION_CAN_FAULT_NONE);
        step(60U, HUB_CMD_NONE);
        expect(0U, 2U);
        assert(!find(0x401U));
        running(0U, false);
        feedback(65U, 1U, MOTION_CAN_STATE_OP_ENABLED, bad[i], MOTION_CAN_FAULT_NONE);
        step(65U, HUB_CMD_NONE);
        expect(0U, 1U);
        assert(hub.state == MOTION_CAN_STATE_FAULT_LATCHED && !find(0x401U));
    }
    running(0U, false);
    in.cmd.pos_mrad = INT32_MIN;
    step(65U, HUB_CMD_TARGET);
    assert(out.result == HUB_REJECTED && hub.target_pos_mrad == -1234);
    in.cmd.pos_mrad = 30000;
    in.cmd.max_vel_crad_s = 9U;
    step(70U, HUB_CMD_TARGET);
    assert(out.result == HUB_REJECTED);
    in.cmd.max_vel_crad_s = 20944U;
    step(75U, HUB_CMD_TARGET);
    assert(out.result == HUB_OK && hub.target_pos_mrad == 30000);
}

static void watchdog_and_sequence(void)
{
    running(0U, false);
    step(110U, HUB_CMD_NONE);
    assert(!find(0U));
    step(111U, HUB_CMD_NONE);
    expect(0U, 1U);
    assert(hub.first_fault == MOTION_CAN_FAULT_CAN_WDG_TIMEOUT);
    running(0U, false);
    feedback(112U, 1U, MOTION_CAN_STATE_OP_ENABLED, 200, MOTION_CAN_FAULT_NONE);
    step(115U, HUB_CMD_NONE);
    expect(0U, 1U);
    running(0U, false);
    feedback(65U, 5U, MOTION_CAN_STATE_OP_ENABLED, 200, MOTION_CAN_FAULT_NONE);
    step(65U, HUB_CMD_NONE);
    assert(hub.axis[0].seq_gap_cnt == 4U);
    for (unsigned i = 0U; i <= 11U; ++i)
    {
        uint32_t now = 70U + 5U * i;
        feedback(now, (i & 1U) ? 5U : 6U, MOTION_CAN_STATE_OP_ENABLED, 200, MOTION_CAN_FAULT_NONE);
        step(now, HUB_CMD_NONE);
    }
    expect(0U, 1U);
    assert(!find(0x401U));
    running(0U, false);
    feedback(65U, 1U, MOTION_CAN_STATE_FAULT_LATCHED, 0, MOTION_CAN_FAULT_VBUS_OVP);
    step(65U, HUB_CMD_NONE);
    assert(expect(0U, 1U)->data[1] == 1U && hub.first_fault == MOTION_CAN_FAULT_VBUS_OVP);
}

static void safety_events(void)
{
    HubEvents_t events = {0};
    HubRx_t f = {.id = 0x081U, .dlc = 4U, .data = {3U, 2U, 0x34U, 0x12U}, .rx_tick_ms = 55U};
    assert(HubEvents_Emcy(&events, &f, false, false));
    f.id = 0x082U;
    f.data[0] = 8U;
    assert(!HubEvents_Emcy(&events, &f, false, false));
    assert(HubEvents_Emcy(&events, &f, true, false));
    f.data[0] = 9U;
    assert(!HubEvents_Emcy(&events, &f, true, false)); /* 严重等级不匹配 */
    f.data[1] = 1U;
    assert(!HubEvents_Emcy(&events, &f, true, false));
    assert(events.warn_count == 1U && events.warn.node == 2U);
    HubFault_t first = HubEvents_TakeFatal(&events);
    assert(first.node == 1U && first.code == 3U && first.aux == 0x1234U && first.ms == 55U);
    assert(HubEvents_TakeFatal(&events).code == MOTION_CAN_FAULT_NONE);
    f.id = 0x081U;
    f.data[0] = 0x0DU;
    f.data[1] = 2U;
    assert(!HubEvents_Emcy(&events, &f, false, true) && events.echo_count == 1U);
    assert(HubEvents_Emcy(&events, &f, false, false));
    f.dlc = 3U;
    assert(!HubEvents_Emcy(&events, &f, false, false));
}

static void cleared(void)
{
    running(0U, false);
    in.safety_latch = true;
    in.fault_gen = 1U;
    in.fault = (HubFault_t){.code = MOTION_CAN_FAULT_OCP_SW, .node = 1U};
    step(65U, HUB_CMD_TARGET);
    assert(!find(0U) && !find(0x401U) && hub.target_pos_mrad == 0);
    step(70U, HUB_CMD_RESET);
    assert(out.result == HUB_REJECTED && !find(0x301U));
    in.tx_quiet = false;
    step(75U, HUB_CMD_CLEAR);
    assert(!find(0U));
    in.tx_quiet = true;
    step(80U, HUB_CMD_CLEAR);
    completed(expect(0U, 2U), 81U);
    step(85U, HUB_CMD_NONE);
    assert(hub.estop_level_cleared && hub.state == MOTION_CAN_STATE_FAULT_LATCHED);
    step(90U, HUB_CMD_RESET);
    completed(expect(0x301U, 4U), 91U);
}

static void reset_transaction(void)
{
    cleared();
    const uint32_t reset_epoch = hub.cmd_epoch;
    in.done.sent = false;
    step(95U, HUB_CMD_NONE);
    assert(out.result == HUB_TX_FAILED && hub.phase == HUB_IDLE && hub.cmd_epoch != reset_epoch);
    cleared();
    const uint32_t waiting_epoch = hub.cmd_epoch;
    feedback(95U, 1U, MOTION_CAN_STATE_FAULT_LATCHED, 0, MOTION_CAN_FAULT_OCP_SW);
    step(95U, HUB_CMD_NONE);
    assert(hub.phase == HUB_IDLE && hub.cmd_epoch != waiting_epoch);
    assert(out.result == HUB_RESET_REFUSED && !out.release_latch && hub.state == MOTION_CAN_STATE_FAULT_LATCHED);
    cleared();
    feedback(89U, 1U, MOTION_CAN_STATE_IDLE, 0, MOTION_CAN_FAULT_NONE);
    step(95U, HUB_CMD_NONE);
    assert(!out.release_latch);
    step(290U, HUB_CMD_NONE);
    assert(out.result == HUB_TIMEOUT && hub.state == MOTION_CAN_STATE_FAULT_LATCHED);
    cleared();
    feedback(95U, 1U, MOTION_CAN_STATE_IDLE, 0, MOTION_CAN_FAULT_NONE);
    step(95U, HUB_CMD_ENABLE);
    assert(out.release_latch && !find(0x301U) && !find(0x401U));
    assert(hub.phase == HUB_UNLOCK_QUIET && hub.state == MOTION_CAN_STATE_FAULT_LATCHED);
    HubMaster_ReleaseConfirmed(&hub, hub.fault_gen);
    assert(hub.state == MOTION_CAN_STATE_IDLE && !hub.estop_level_cleared);
    cleared();
    ++in.fault_gen;
    in.bus_off = true;
    feedback(95U, 1U, MOTION_CAN_STATE_IDLE, 0, MOTION_CAN_FAULT_NONE);
    step(95U, HUB_CMD_CLEAR);
    assert(!out.release_latch && !hub.estop_level_cleared && !hub.axis[0].online && !out.count);
    in.bus_off = false;
    feedback(100U, 2U, MOTION_CAN_STATE_IDLE, 0, MOTION_CAN_FAULT_NONE);
    --rx[0].gen;
    step(100U, HUB_CMD_ENABLE);
    assert(!hub.axis[0].online && hub.state == MOTION_CAN_STATE_FAULT_LATCHED && !out.count);
}

static void batched_feedback(void)
{
    cleared();
    feedback(95U, 2U, MOTION_CAN_STATE_FAULT_LATCHED, 0, MOTION_CAN_FAULT_OCP_SW);
    rx[1] = rx[0];
    feedback(94U, 1U, MOTION_CAN_STATE_IDLE, 0, MOTION_CAN_FAULT_NONE);
    in.rx_count = 2U;
    step(95U, HUB_CMD_NONE);
    assert(!out.release_latch && hub.state == MOTION_CAN_STATE_FAULT_LATCHED);
    assert(hub.first_fault == MOTION_CAN_FAULT_OCP_SW && out.result == HUB_RESET_REFUSED);

    running(0U, false);
    feedback(65U, 1U, MOTION_CAN_STATE_OP_ENABLED, 100, MOTION_CAN_FAULT_NONE);
    step(110U, HUB_CMD_NONE);
    assert(hub.axis[0].last_seq_advance_ms == 65U);
    step(116U, HUB_CMD_NONE);
    expect(0U, 1U);

    init(false);
    feedback(0U, 1U, MOTION_CAN_STATE_IDLE, 20, MOTION_CAN_FAULT_NONE);
    step(0U, HUB_CMD_ENABLE);
    completed(expect(0x301U, 6U), 1U);
    step(5U, HUB_CMD_NONE);
    feedback(205U, 2U, MOTION_CAN_STATE_IDLE, 20, MOTION_CAN_FAULT_NONE);
    step(205U, HUB_CMD_NONE);
    assert(!find(0x301U) && out.cancel_ordinary && hub.phase == HUB_IDLE);
}

static void dual_interlock(void)
{
    running(0U, true);
    const MotionCan_StepperFeedbackFrame_t fb = {.seq = 1U, .state = MOTION_CAN_STATE_FAULT_LATCHED,
                                                 .fault_code = MOTION_CAN_FAULT_HARD_LIMIT};
    rx[0] = (HubRx_t){.id = 0x182U, .rx_tick_ms = 65U};
    assert(MotionCan_EncodeStepperFeedback(&fb, rx[0].data, &rx[0].dlc) == MOTION_CAN_OK);
    in.rx_count = 1U;
    step(65U, HUB_CMD_NONE);
    assert(expect(0U, 1U)->data[1] == 2U && hub.first_node == 2U && !find(0x401U));
}

static void phased_schedule(void)
{
    running(0U, true);
    unsigned hb = 0U, hold = 0U;
    for (unsigned i = 1U; i <= 300U; ++i)
    {
        uint32_t now = 60U + i * 5U;
        feedback(now, i & 15U, MOTION_CAN_STATE_OP_ENABLED, 0, MOTION_CAN_FAULT_NONE);
        step(now, HUB_CMD_NONE);
        expect(0x401U, (uint8_t)i);
        assert(out.count <= 2U);
        if (find(0x700U)) { expect(0x700U, 3U); ++hb; }
        if (find(0x202U)) { assert((i & 1U) == 0U); ++hold; }
    }
    assert(hb == 15U && hold == 0U);
    step(1575U, HUB_CMD_NONE);
    expect(0x401U, 45U);
}

static void uart_receive(const char *text)
{
    uart.ISR = USART_ISR_RXNE_RXFNE;
    while (*text)
    {
        uart.RDR = (uint8_t)*text++;
        BSP_UartG0_Irq();
    }
}

static void uart_expect(const char *text)
{
    char line[64];
    const bool received = BSP_UartG0_ReadLine(line, sizeof(line), &in.cmd.epoch);
    if (text) { assert(received && !strcmp(line, text)); }
    else { assert(!received); }
}

static void uart_epoch_fences(void)
{
    BSP_UartG0_Start("estop");
    cleared();
    BSP_UartG0_SetEpoch(hub.cmd_epoch);
    uart_receive("enable 1\r\n");
    feedback(95U, 1U, MOTION_CAN_STATE_IDLE, 0, MOTION_CAN_FAULT_NONE);
    step(95U, HUB_CMD_NONE);
    assert(out.release_latch);
    HubMaster_ReleaseConfirmed(&hub, hub.fault_gen);
    in.safety_latch = false;
    BSP_UartG0_SetEpoch(hub.cmd_epoch);
    uart_expect("enable 1");
    in.cmd.kind = HUB_CMD_ENABLE;
    in.now_ms = 100U;
    HubMaster_Step5ms(&hub, &in, &out);
    assert(out.result == HUB_REJECTED && !find(0x301U));

    enabling(0U, false);
    BSP_UartG0_SetEpoch(hub.cmd_epoch);
    uart_receive("pos 1 987\n");
    feedback(60U, 0U, MOTION_CAN_STATE_OP_ENABLED, -1234, MOTION_CAN_FAULT_NONE);
    step(60U, HUB_CMD_NONE);
    BSP_UartG0_SetEpoch(hub.cmd_epoch);
    uart_expect("pos 1 987");
    in.cmd.kind = HUB_CMD_TARGET;
    in.cmd.pos_mrad = 987;
    in.now_ms = 65U;
    HubMaster_Step5ms(&hub, &in, &out);
    assert(out.result == HUB_REJECTED && hub.target_pos_mrad == -1234);
    for (unsigned i = 0U; i < 16U; ++i) { uart_receive("enable 1\n"); }
    uart_receive("estop\n");
    BSP_UartG0_SetEpoch(99U);
    uart_expect("estop");
    uart_expect(NULL);
    uart_receive("disable\n");
    uart_expect("disable");
    assert(in.cmd.epoch == 99U);
}

static void cli_consume(const char *text)
{
    uart_expect(text);
    cli_line(text, in.cmd.epoch);
}

static void control_tick(uint32_t ms)
{
    port_time = ms;
    control_step();
}

static void enqueue_feedback(uint32_t ms, uint8_t seq, MotionCan_State_t state, MotionCan_FaultCode_t fault)
{
    feedback(ms, seq, state, -1234, fault);
    (void)receive(rx[0].id, rx[0].dlc, rx[0].data, ms, port_status.gen, port_status.latched);
}

static void cli_init(void)
{
    init(false);
    const bool created = MasterTasks_Create();
    assert(created);
    BSP_UartG0_Start("estop");
    BSP_UartG0_SetEpoch(hub.cmd_epoch);
    port_status = (CanStatus_t){.quiet = true};
    control_frames = enable_frames = disable_frames = 0U;
    motion_frames[0] = motion_frames[1] = axis_off_frames[0] = axis_off_frames[1] = 0U;
    telemetry = (Telemetry_t){0};
    first = (HubFault_t){0};
}

static void dual_cli(void)
{
    cli_init();
    const char *valid[] = {"home 2", "enable 2", "move 2 24000 5000", "disable 1", "disable 2", "reset 1", "reset 2"};
    const HubCommandKind_t kinds[] = {HUB_CMD_HOME, HUB_CMD_ENABLE, HUB_CMD_MOVE, HUB_CMD_DISABLE,
                                      HUB_CMD_DISABLE, HUB_CMD_RESET, HUB_CMD_RESET};
    for (unsigned i = 0; i < sizeof(valid)/sizeof(valid[0]); ++i) {
        cli_line(valid[i], 7U);
        HubCommand_t cmd;
        osStatus_t result = osMessageQueueGet(commands, &cmd, NULL, 0U);
        assert(result == osOK && cmd.kind == kinds[i] && cmd.epoch == 7U);
        assert(cmd.node == ((i == 3U || i == 5U) ? 1U : 2U));
        if (i == 2U) { assert(cmd.pos_001mm == 24000U && cmd.freq_hz == 5000U); }
    }
    const char *invalid[] = {"home 1", "move 2 24001 500", "move 2 1 499", "move 2 0 5001", "move 2 -1 600", "disable 3"};
    for (unsigned i = 0; i < sizeof(invalid)/sizeof(invalid[0]); ++i) { cli_line(invalid[i], 7U); }
    assert(!cli_depth && !disable_pending);
    MotionCan_StepperFeedbackFrame_t fb = {.state = MOTION_CAN_STATE_IDLE, .actual_pos_001mm = 123U};
    uint8_t data[8], dlc;
    assert(MotionCan_EncodeStepperFeedback(&fb, data, &dlc) == MOTION_CAN_OK);
    hub.dual = true;
    (void)receive(0x182U, dlc, data, 1U, 0U, false);
    control_tick(5U);
    assert(telemetry.stepper_online && telemetry.stepper_pos == 123U);
}

static void cli_queued_axis_stop(void)
{
    for (unsigned mode = 0U; mode < 5U; ++mode) {
        cli_init();
        hub.dual = true;
        hub.cmd_epoch = 7U;
        hub.phase_tick = 2U;
        hub.phase = HUB_RUN;
        hub.state = MOTION_CAN_STATE_OP_ENABLED;
        hub.axis[0].active = hub.axis[1].active = hub.axis[1].homing = true;
        unsigned count = mode == 4U ? MASTER_COMMAND_DEPTH - 1U : 1U;
        for (unsigned i = 0; i < count; ++i) { cli_line("pos 1 100", 7U); }
        cli_line("disable 1", mode == 1U ? 6U : 7U);
        assert(cli_depth == count + 1U);
        if (mode == 2U) { BSP_CanG0_Trip(MOTION_CAN_NODE_FOC_G431); }
        if (mode == 3U) { cli_line("disable", 7U); }
        MotionCan_StepperFeedbackFrame_t fb = {.state = MOTION_CAN_STATE_IDLE};
        uint8_t data[8], dlc;
        assert(MotionCan_EncodeStepperFeedback(&fb, data, &dlc) == MOTION_CAN_OK);
        (void)receive(0x182U, dlc, data, 0U, 0U, false);
        control_tick(0U);
        uint32_t before = motion_frames[0];
        control_tick(5U);
        if (mode == 0U || mode == 4U) {
            assert(axis_off_frames[0] == 1U && hub.phase == HUB_AXIS_OFF_TX);
            assert(before == motion_frames[0] && !motion_frames[1] && !disable_frames);
        } else {
            assert(!axis_off_frames[0]);
            if (mode == 2U) { assert(port_status.latched && !motion_frames[0]); }
            if (mode == 3U) { assert(disable_frames == 1U && !motion_frames[0]); }
        }
        assert(!cli_depth);
    }
}

static void cli_both_stops(void)
{
    for (unsigned node = 1U; node <= 2U; ++node) {
        for (unsigned mode = 0U; mode < 3U; ++mode) {
            cli_init();
            hub.dual = true;
            hub.phase = HUB_RUN;
            hub.phase_tick = 3U;
            hub.state = MOTION_CAN_STATE_OP_ENABLED;
            hub.axis[0].active = hub.axis[1].active = true;
            cli_line(node == 1U ? "disable 1" : "disable 2", 0U);
            cli_line(node == 1U ? "disable 2" : "disable 1", 0U);
            control_tick(0U);
            assert(axis_off_frames[node-1U] == 1U && !axis_off_frames[2U-node]);
            if (mode == 1U) { BSP_CanG0_Trip(MOTION_CAN_NODE_FOC_G431); }
            if (mode == 2U) { cli_line("disable", hub.cmd_epoch); }
            if (node == 1U) { enqueue_feedback(4U, 0U, MOTION_CAN_STATE_IDLE, MOTION_CAN_FAULT_NONE); }
            else {
                MotionCan_StepperFeedbackFrame_t fb = {.state = MOTION_CAN_STATE_IDLE};
                uint8_t data[8], dlc;
                assert(MotionCan_EncodeStepperFeedback(&fb, data, &dlc) == MOTION_CAN_OK);
                (void)receive(0x182U, dlc, data, 4U, 0U, false);
            }
            control_tick(5U);
            control_tick(10U);
            assert(!queued_stops && !cli_depth);
            assert(axis_off_frames[2U-node] == (mode == 0U ? 1U : 0U));
            assert(disable_frames == (mode == 2U ? 1U : 0U));
        }
    }
}

static void cli_control_fences(void)
{
    cli_init();
    enqueue_feedback(0U, 0U, MOTION_CAN_STATE_FAULT_LATCHED, MOTION_CAN_FAULT_CAN_WDG_TIMEOUT);
    control_tick(0U);
    assert(port_status.latched && port_status.gen == 1U && first.code == 0x0CU && first.node == 1U);
    control_tick(5U);
    enqueue_feedback(10U, 1U, MOTION_CAN_STATE_FAULT_LATCHED, MOTION_CAN_FAULT_CAN_WDG_TIMEOUT);
    control_tick(10U);
    assert(port_status.gen == 1U);
    uart_receive("clear_estop\n");
    cli_consume("clear_estop");
    control_tick(15U);
    control_tick(20U);
    uart_receive("reset 1\n");
    cli_consume("reset 1");
    control_tick(25U);
    assert(control_frames == 1U);
    uart_receive("enable 1\nenable 1\ndisable\nenable 1\n");
    cli_consume("enable 1");
    cli_consume("enable 1");
    before_release = uart_receive;
    enqueue_feedback(30U, 2U, MOTION_CAN_STATE_IDLE, MOTION_CAN_FAULT_NONE);
    control_tick(30U);
    before_release = NULL;
    assert(!port_status.latched && !cli_depth && telemetry.reset_done);
    cli_consume("disable");
    control_tick(35U);
    assert(telemetry.result == HUB_REJECTED && disable_frames == 1U && hub.phase == HUB_IDLE);
    cli_consume("enable 1");
    cli_consume("enable 1");
    control_tick(40U);
    control_tick(45U);
    assert(control_frames == 1U && hub.phase == HUB_IDLE);
    uart_receive("enable 1\n");
    cli_consume("enable 1");
    control_tick(50U);
    enqueue_feedback(105U, 3U, MOTION_CAN_STATE_IDLE, MOTION_CAN_FAULT_NONE);
    control_tick(105U);
    assert(control_frames == 3U);
    uart_receive("pos 1 987\n");
    enqueue_feedback(110U, 4U, MOTION_CAN_STATE_OP_ENABLED, MOTION_CAN_FAULT_NONE);
    control_tick(110U);
    cli_consume("pos 1 987");
    control_tick(115U);
    assert(hub.phase == HUB_RUN && hub.target_pos_mrad == -1234 && telemetry.result == HUB_REJECTED);
    uart_receive("pos 1 987\n");
    cli_consume("pos 1 987");
    control_tick(120U);
    assert(hub.target_pos_mrad == 987);
    uart_receive("disable\n");
    cli_consume("disable");
    control_tick(125U);
    assert(disable_frames == 2U && hub.phase == HUB_DISABLE_TX && !hub.target_pos_mrad);
}

static void cli_disable_confirmation(void)
{
    cli_init();
    hub.dual = true;
    hub.axis[0].active = hub.axis[1].active = true;
    request_disable(&out, 0U);
    completed(expect(0U, MOTION_CAN_ESTOP_SAFE_DISABLE), 1U);
    feedback(4U, 0U, MOTION_CAN_STATE_IDLE, 0, MOTION_CAN_FAULT_NONE);
    step(5U, HUB_CMD_NONE);
    step(51U, HUB_CMD_NONE);
    assert(hub.state == MOTION_CAN_STATE_FAULT_LATCHED);
    cli_init();
    request_disable(&out, 0U);
    request_disable(&out, 150U);
    assert(hub.disable_since_ms == 0U);
    step(200U, HUB_CMD_NONE);
    assert(hub.state == MOTION_CAN_STATE_FAULT_LATCHED);
    cli_init();
    enqueue_feedback(0U, 0U, MOTION_CAN_STATE_IDLE, MOTION_CAN_FAULT_NONE);
    uart_receive("enable 1\n");
    cli_consume("enable 1");
    control_tick(0U);
    enqueue_feedback(55U, 1U, MOTION_CAN_STATE_IDLE, MOTION_CAN_FAULT_NONE);
    control_tick(55U);
    assert(enable_frames == 1U);
    control_tick(95U);
    assert(disable_frames == 1U && telemetry.result == HUB_TIMEOUT);
    control_tick(100U);
    assert(hub.phase == HUB_WAIT_IDLE);
    uart_receive("enable 1\n");
    enqueue_feedback(105U, 2U, MOTION_CAN_STATE_IDLE, MOTION_CAN_FAULT_NONE);
    control_tick(105U);
    assert(hub.phase == HUB_IDLE);
    cli_consume("enable 1");
    control_tick(110U);
    assert(telemetry.result == HUB_REJECTED && control_frames == 2U && hub.phase == HUB_IDLE);
    uart_receive("enable 1\n");
    cli_consume("enable 1");
    control_tick(115U);
    assert(control_frames == 3U && hub.phase == HUB_MODE_TX);
}

static void cli_disable_priority(void)
{
    for (unsigned split = 0U; split < 3U; ++split)
    {
        cli_init();
        if (split == 2U)
        {
            hub.cmd_epoch = UINT32_MAX;
            BSP_UartG0_SetEpoch(hub.cmd_epoch);
        }
        const uint32_t modes = split ? 1U : 0U;
        enqueue_feedback(0U, 0U, MOTION_CAN_STATE_IDLE, MOTION_CAN_FAULT_NONE);
        control_tick(0U);
        uart_receive("enable 1\ndisable\n");
        cli_consume("enable 1");
        /* 控制任务可能在 CLI 取走两行之间抢占，第二行仍带选模式前的代次。 */
        if (split)
        {
            control_tick(5U);
            assert(hub.phase == HUB_MODE_TX);
        }
        cli_consume("disable");
        const uint32_t stop_ms = split ? 10U : 5U;
        control_tick(stop_ms);
        assert(disable_frames == 1U && hub.phase == HUB_DISABLE_TX && !cli_depth);
        assert(telemetry.result == HUB_OK && control_frames == modes);
        for (uint8_t seq = 1U; seq <= 14U; ++seq)
        {
            const uint32_t now = stop_ms + 5U * seq;
            enqueue_feedback(now, seq, MOTION_CAN_STATE_IDLE, MOTION_CAN_FAULT_NONE);
            control_tick(now);
            assert(hub.phase == HUB_IDLE && !enable_frames && control_frames == modes);
        }
    }
}

static void cli_disable_guards(void)
{
    cli_init();
    for (unsigned i = 0U; i < MASTER_COMMAND_DEPTH; ++i)
    {
        uart_receive("enable 1\n");
        cli_consume("enable 1");
    }
    assert(cli_depth == MASTER_COMMAND_DEPTH);
    uart_receive("disable\n");
    cli_consume("disable");
    enqueue_feedback(0U, 0U, MOTION_CAN_STATE_IDLE, MOTION_CAN_FAULT_NONE);
    control_tick(0U);
    assert(disable_frames == 1U && !control_frames && !cli_depth);

    cli_init();
    uart_receive("disable\n");
    cli_consume("disable");
    BSP_CanG0_Trip(MOTION_CAN_NODE_FOC_G431);
    control_tick(0U);
    assert(!disable_pending && !disable_frames && hub.state == MOTION_CAN_STATE_FAULT_LATCHED);
    uart_receive("disable\n");
    cli_consume("disable");
    control_tick(5U);
    assert(telemetry.result == HUB_REJECTED && !disable_frames && port_status.latched);
    assert(!hub.estop_level_cleared);
}

static void seed_revocation(void)
{
    init(false);
    feedback(0U, 0U, MOTION_CAN_STATE_IDLE, 29999, MOTION_CAN_FAULT_NONE);
    step(0U, HUB_CMD_ENABLE);
    completed(expect(0x301U, 6U), 1U);
    const uint32_t epoch = hub.cmd_epoch;
    for (unsigned i = 1U; i <= 210U; ++i)
    {
        feedback(i * 5U, i & 15U, MOTION_CAN_STATE_IDLE, 30001, MOTION_CAN_FAULT_NONE);
        step(i * 5U, HUB_CMD_NONE);
        if (i == 1U) { assert(out.cancel_ordinary && hub.cmd_epoch != epoch && hub.phase == HUB_IDLE); }
        assert(!find(0x301U));
    }
    feedback(1055U, 3U, MOTION_CAN_STATE_IDLE, 29999, MOTION_CAN_FAULT_NONE);
    step(1055U, HUB_CMD_NONE);
    assert(!find(0x301U));
    step(1060U, HUB_CMD_ENABLE);
    expect(0x301U, 6U);

    for (unsigned i = 0U; i < 4U; ++i)
    {
        init(false);
        feedback(0U, 0U, MOTION_CAN_STATE_IDLE, 1, MOTION_CAN_FAULT_NONE);
        step(0U, HUB_CMD_ENABLE);
        feedback(5U, 1U, i == 0U ? MOTION_CAN_STATE_HOMING : i == 1U ? MOTION_CAN_STATE_OP_ENABLED : MOTION_CAN_STATE_IDLE,
                 i == 2U ? INT16_MIN : 0, i == 3U ? MOTION_CAN_FAULT_STEP_LOSS_WARN : MOTION_CAN_FAULT_NONE);
        step(5U, HUB_CMD_NONE);
        assert(out.cancel_ordinary && !find(0x301U));
        if (i == 1U) { expect(0U, 2U); }
        else { assert(hub.phase == HUB_IDLE); }
    }
}

static void seed_deadline(void)
{
    const uint32_t start = UINT32_MAX - 100U;
    for (unsigned i = 0U; i < 2U; ++i)
    {
        init(false);
        feedback(start, 0U, MOTION_CAN_STATE_IDLE, 0, MOTION_CAN_FAULT_NONE);
        step(start, HUB_CMD_ENABLE);
        if (i) { completed(expect(0x301U, 6U), start + 160U); }
        feedback(start + 165U, 1U, MOTION_CAN_STATE_IDLE, 1, MOTION_CAN_FAULT_NONE);
        step(start + 165U, HUB_CMD_NONE);
        assert(hub.phase == HUB_IDLE && out.result == HUB_TIMEOUT && out.cancel_ordinary);
        feedback(start + 200U, 2U, MOTION_CAN_STATE_IDLE, 2, MOTION_CAN_FAULT_NONE);
        step(start + 200U, HUB_CMD_NONE);
        assert(hub.phase == HUB_IDLE && !find(0x301U));
    }
}

static void fatal_overrides_disable(void)
{
    init(false);
    feedback(5U, 2U, MOTION_CAN_STATE_FAULT_LATCHED, 0, MOTION_CAN_FAULT_NONE);
    rx[1] = rx[0];
    feedback(4U, 1U, MOTION_CAN_STATE_OP_ENABLED, 0, MOTION_CAN_FAULT_NONE);
    in.rx_count = 2U;
    step(5U, HUB_CMD_NONE);
    assert(out.count == 1U && expect(0U, 1U)->token == 0U && hub.first_fault == MOTION_CAN_FAULT_INTERNAL);
    enabling(0U, false);
    feedback(100U, 0U, MOTION_CAN_STATE_FAULT_LATCHED, 0, MOTION_CAN_FAULT_CAN_BUS_OFF);
    step(100U, HUB_CMD_NONE);
    assert(out.count == 1U && expect(0U, 1U)->data[1] == 1U && hub.first_fault == MOTION_CAN_FAULT_CAN_BUS_OFF);
}

static void cold_fault_sync(void)
{
    init(false);
    feedback(0U, 1U, MOTION_CAN_STATE_FAULT_LATCHED, 0, MOTION_CAN_FAULT_CAN_WDG_TIMEOUT);
    step(0U, HUB_CMD_NONE);
    assert(expect(0U, 1U)->data[1] == 1U && out.cancel_ordinary);
    assert(hub.first_node == 1U && hub.first_fault == 0x0CU && hub.state == MOTION_CAN_STATE_FAULT_LATCHED);
    step(5U, HUB_CMD_CLEAR);
    assert(out.result == HUB_REJECTED && !find(0U));
    in.safety_latch = true;
    ++in.fault_gen;
    step(10U, HUB_CMD_NONE);
    for (unsigned i = 0U; i < 4U; ++i)
    {
        feedback(15U + 5U * i, i, MOTION_CAN_STATE_FAULT_LATCHED, 0, MOTION_CAN_FAULT_CAN_WDG_TIMEOUT);
        step(15U + 5U * i, HUB_CMD_NONE);
        assert(!out.count && hub.fault_gen == 1U && hub.first_fault == 0x0CU);
    }
    step(35U, HUB_CMD_CLEAR);
    completed(expect(0U, 2U), 36U);
    step(40U, HUB_CMD_NONE);
    step(45U, HUB_CMD_RESET);
    completed(expect(0x301U, 4U), 46U);
    feedback(50U, 4U, MOTION_CAN_STATE_IDLE, 0, MOTION_CAN_FAULT_NONE);
    step(50U, HUB_CMD_NONE);
    assert(out.release_latch && hub.state == MOTION_CAN_STATE_FAULT_LATCHED && !find(0x301U));
    HubMaster_ReleaseConfirmed(&hub, hub.fault_gen);
    assert(hub.state == MOTION_CAN_STATE_IDLE);
    init(false);
    feedback(0U, 1U, MOTION_CAN_STATE_IDLE, 0, MOTION_CAN_FAULT_NONE);
    step(0U, HUB_CMD_ENABLE);
    feedback(5U, 2U, MOTION_CAN_STATE_IDLE, 0, MOTION_CAN_FAULT_OCP_HW);
    step(5U, HUB_CMD_NONE);
    assert(expect(0U, 1U)->data[1] == 1U && hub.first_fault == MOTION_CAN_FAULT_OCP_HW);
}

int main(void)
{
    RUN(dual_cli);
    RUN(cli_queued_axis_stop);
    RUN(cli_both_stops);
    RUN(cli_control_fences);
    RUN(cli_disable_confirmation);
    RUN(cli_disable_priority);
    RUN(cli_disable_guards);
    RUN(uart_epoch_fences);
    RUN(seed_revocation);
    RUN(seed_deadline);
    RUN(cold_fault_sync);
    RUN(fatal_overrides_disable);
    RUN(cold_start_and_fences);
    RUN(enable_timeout_and_unexpected_op);
    RUN(position_guards);
    RUN(watchdog_and_sequence);
    RUN(safety_events);
    RUN(reset_transaction);
    RUN(batched_feedback);
    RUN(dual_interlock);
    RUN(phased_schedule);
    printf("[PASS] hub %u groups\n", groups);
    return 0;
}
