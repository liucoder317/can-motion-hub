#include "master_tasks.h"
#include "master_cfg.h"
#include "hub_master.h"
#include "bsp_can_g0.h"
#include "bsp_uart_g0.h"
#ifndef MASTER_TASKS_HOST_TEST
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "cmsis_compiler.h"
#endif

#include <stdio.h>
#include <string.h>

#define CLI_STOP 16U
#define STOP_LINE "estop"
#define SAFETY_FLAGS (CAN_ALERT_FATAL | CAN_ALERT_LOST | CAN_ALERT_BO | CAN_ALERT_RETRY | CLI_STOP)

typedef struct
{
    uint32_t jitter_ms, gaps, overruns;
    int32_t target;
    int16_t position;
    uint8_t state, phase, online, fault, node, warning;
    HubResult_t result;
    uint32_t result_seq;
    uint16_t stepper_pos;
    uint8_t stepper_state, stepper_online, stepper_homed;
    bool reset_done;
} Telemetry_t;

static osThreadId_t safety_id, motion_id;
static osMessageQueueId_t commands;
/* 人工封波可跨选模式和使能，不能跨故障解锁。与 CLI 通过短临界区交接。 */
static volatile bool disable_pending;
static uint32_t disable_epoch;
static HubEvents_t events;
static HubFault_t first;
static HubRx_t ring[MASTER_FEEDBACK_DEPTH], batch[MASTER_FEEDBACK_DEPTH];
static volatile uint32_t head, tail, drops;
static Telemetry_t telemetry;
/* 以下状态仅由控制任务读写。 */
static HubMaster_t hub;
static HubCompletion_t rejected;
static uint8_t queued_stops, first_stop; /* 已验代的各轴失能，控制任务独占，按到达顺序串行处理 */
static uint32_t disable_floor; /* 最近一次解锁或已消费的有效 CLI 命令代次 */

static void notify(uint32_t flags)
{
    (void)osThreadFlagsSet(safety_id, flags);
}

static bool receive(uint16_t id, uint8_t dlc, const uint8_t *data, uint32_t ms, uint32_t gen, bool latched)
{
    HubRx_t rx = {.id = id, .dlc = dlc, .rx_tick_ms = ms, .gen = gen};
    memcpy(rx.data, data, dlc);
    if (id == MOTION_CAN_ID_EMCY_FOC || id == MOTION_CAN_ID_EMCY_STEPPER)
    {
        return HubEvents_Emcy(&events, &rx, true, latched);
    }
    if (id != MOTION_CAN_ID_TPDO1_FOC && id != MOTION_CAN_ID_TPDO1_STEPPER) { return false; }
    if (head - tail >= MASTER_FEEDBACK_DEPTH) { ++drops; return true; }
    else
    {
        ring[head % MASTER_FEEDBACK_DEPTH] = rx;
        __DMB();
        ++head;
    }
    return false;
}

static void canSafetyTask(void *argument)
{
    (void)argument;
    for (;;)
    {
        const uint32_t flags = osThreadFlagsWait(SAFETY_FLAGS, osFlagsWaitAny, 1U);
        const bool manual = !(flags & osFlagsError) && (flags & CLI_STOP);
        taskENTER_CRITICAL();
        const uint32_t pending = BSP_CanG0_TakeAlerts();
        const HubFault_t fatal = HubEvents_TakeFatal(&events);
        if (pending || manual)
        {
            if (first.code == MOTION_CAN_FAULT_NONE)
            {
                first = fatal;
                if (!first.code)
                {
                    first.code = (pending & CAN_ALERT_BO) ? MOTION_CAN_FAULT_CAN_BUS_OFF :
                                 (pending & CAN_ALERT_LOST) ? MOTION_CAN_FAULT_INTERNAL : MOTION_CAN_FAULT_ESTOP_BROADCAST;
                    first.ms = BSP_CanG0_NowMs();
                }
            }
            /* 总线离线进入沿已在单点采样中封锁发送并递增代次。 */
            if (!(pending & CAN_ALERT_BO)) { BSP_CanG0_Trip(fatal.node); }
        }
        taskEXIT_CRITICAL();
        BSP_CanG0_SendEstopUrgent();
    }
}

static uint8_t drain(void)
{
    const uint32_t end = head;
    uint8_t count = 0U;
    __DMB();
    while (tail != end && count < MASTER_FEEDBACK_DEPTH)
    {
        batch[count++] = ring[tail % MASTER_FEEDBACK_DEPTH];
        __DMB();
        ++tail;
    }
    return count;
}

/* 人工封波也复用已有的发送确认、失败重试和新鲜空闲反馈事务。 */
static void request_disable(HubOutput_t *out, uint32_t now)
{
    const MotionCan_EstopFrame_t stop = {.cmd = MOTION_CAN_ESTOP_SAFE_DISABLE};
    *out = (HubOutput_t){.count = 1U, .cancel_ordinary = true};
    hub.state = MOTION_CAN_STATE_IDLE;
    if (hub.phase != HUB_DISABLE_TX && hub.phase != HUB_WAIT_IDLE) { hub.disable_since_ms = now; }
    hub.phase = HUB_DISABLE_TX;
    for (unsigned i = 0; i < 2U; ++i) { hub.axis[i].awaiting_stop |= hub.axis[i].active; }
    hub.axis[0].stopping = hub.axis[1].stopping = false;
    hub.axis[0].active = hub.axis[1].active = hub.axis[1].homing = hub.moving = false;
    hub.idle_mask = hub.dual ? 3U : 1U;
    hub.pending.kind = HUB_CMD_NONE;
    hub.start_ms = now;
    hub.target_pos_mrad = 0;
    hub.max_vel_crad_s = 0U;
    ++hub.cmd_epoch;
    if (++hub.token == 0U) { ++hub.token; }
    HubTx_t *tx = &out->tx[0];
    tx->id = MOTION_CAN_ID_ESTOP;
    tx->gen = hub.fault_gen;
    tx->token = hub.token;
    (void)MotionCan_EncodeEstop(&stop, tx->data, &tx->dlc);
}

static void dispatch(HubOutput_t *out)
{
    for (unsigned i = 0U; i < out->count; ++i)
    {
        const HubTx_t *tx = &out->tx[i];
        if (tx->id == MOTION_CAN_ID_ESTOP && tx->data[0] == MOTION_CAN_ESTOP_LATCH)
        {
            taskENTER_CRITICAL();
            if (!first.code)
            {
                first.code = hub.first_fault;
                first.node = tx->data[1];
                first.ms = BSP_CanG0_NowMs();
            }
            BSP_CanG0_Trip(tx->data[1]);
            taskEXIT_CRITICAL();
            notify(CAN_ALERT_RETRY);
            return;
        }
    }
    if (out->cancel_ordinary) { BSP_CanG0_CancelOrdinary(); }
    if (out->release_latch)
    {
        taskENTER_CRITICAL();
        if (BSP_CanG0_Release(hub.fault_gen))
        {
            HubMaster_ReleaseConfirmed(&hub, hub.fault_gen);
            first = (HubFault_t){.code = MOTION_CAN_FAULT_NONE};
            disable_floor = hub.cmd_epoch;
        }
        else { out->result = HUB_RESET_REFUSED; }
        taskEXIT_CRITICAL();
        return;
    }
    for (unsigned i = 0U; i < out->count; ++i)
    {
        const HubTx_t *tx = &out->tx[i];
        const CanRequest_t request = {.id = tx->id, .dlc = tx->dlc, .data = tx->data,
                                      .gen = tx->gen, .token = tx->token};
        if (!BSP_CanG0_TrySend(&request) && tx->token)
        {
            rejected = (HubCompletion_t){.gen = tx->gen, .token = tx->token, .ms = BSP_CanG0_NowMs()};
        }
    }
}

/* 唯一生产者 CLI 的优先级低于控制任务。按本拍长度轮转一次，
   提前取出当代单轴失能，其他命令保序，避免对端正常收尾时清掉失能。 */
static bool take_command(HubCommand_t *cmd)
{
    const bool available = hub.phase == HUB_RUN || hub.phase == HUB_IDLE;
    if (hub.state != MOTION_CAN_STATE_FAULT_LATCHED &&
        (available || hub.phase == HUB_AXIS_OFF_TX || hub.phase == HUB_WAIT_OFF)) {
        uint32_t count = osMessageQueueGetCount(commands);
        for (uint32_t i = 0U; i < count && i < MASTER_COMMAND_DEPTH; ++i) {
            HubCommand_t next;
            if (osMessageQueueGet(commands, &next, NULL, 0U) != osOK) { break; }
            if (next.kind == HUB_CMD_DISABLE && next.epoch == hub.cmd_epoch &&
                (next.node == 1U || (next.node == 2U && hub.dual))) {
                if (available || next.node != hub.manage_node) {
                    if (!queued_stops) { first_stop = next.node; }
                    queued_stops |= (uint8_t)(1U << (next.node - 1U));
                }
            } else {
                /* 刚释放一个槽，轮转期间没有并发生产者。 */
                (void)osMessageQueuePut(commands, &next, 0U, 0U);
            }
        }
        if (hub.pending.kind == HUB_CMD_DISABLE) {
            queued_stops &= (uint8_t)~(1U << (hub.pending.node - 1U));
            first_stop = queued_stops;
            return false;
        }
        if (available && queued_stops) {
            uint8_t node = queued_stops == 3U ? first_stop : queued_stops;
            *cmd = (HubCommand_t){.kind = HUB_CMD_DISABLE, .node = node, .epoch = hub.cmd_epoch};
            queued_stops &= (uint8_t)~(1U << (node - 1U));
            first_stop = queued_stops;
            hub.pending.kind = HUB_CMD_NONE;
            return true;
        }
    }
    return hub.pending.kind == HUB_CMD_NONE && osMessageQueueGet(commands, cmd, NULL, 0U) == osOK;
}

static void control_step(void)
{
    CanStatus_t can;
    HubInput_t in = {0};
    HubOutput_t out;
    BSP_CanG0_Poll();
    BSP_CanG0_Status(&can);
    taskENTER_CRITICAL();
    const bool manual_disable = disable_pending && can.gen == hub.fault_gen;
    const uint32_t stop_epoch = disable_epoch;
    disable_pending = false;
    in.fault = first;
    taskEXIT_CRITICAL();
    if (can.gen != hub.fault_gen)
    {
        (void)osMessageQueueReset(commands);
        rejected.token = 0U;
    }
    const bool got_cmd = !manual_disable && take_command(&in.cmd);
    in.fault_gen = can.gen;
    in.safety_latch = can.latched;
    in.bus_off = can.offline;
    in.tx_quiet = can.quiet;
    in.done = (HubCompletion_t){.gen = can.done_gen, .token = can.token, .ms = can.done_ms, .sent = can.sent};
    if (rejected.token) { in.done = rejected; rejected.token = 0U; }
    in.rx_count = drain();
    in.rx = batch;
    in.now_ms = BSP_CanG0_NowMs();
    const uint32_t previous_epoch = hub.cmd_epoch;
    /* CLI 按收行顺序提交。用已取出的有效命令推进下界，保留同代封波，允许选模式时回绕。 */
    if (got_cmd && in.cmd.epoch == previous_epoch) { disable_floor = previous_epoch; }
    HubMaster_Step5ms(&hub, &in, &out);
    if (manual_disable)
    {
        /* 按距当前代次的无符号差排除解锁前仍滞留在 UART 的行。 */
        if (can.latched || can.offline || hub.state == MOTION_CAN_STATE_FAULT_LATCHED || out.release_latch ||
            previous_epoch - stop_epoch > previous_epoch - disable_floor)
        {
            out.result = HUB_REJECTED;
        }
        else
        {
            disable_floor = stop_epoch;
            request_disable(&out, in.now_ms);
        }
    }
    if (hub.state == MOTION_CAN_STATE_FAULT_LATCHED || hub.phase == HUB_DISABLE_TX || hub.phase == HUB_WAIT_IDLE) {
        queued_stops = 0U;
    }
    /* 解锁也是复位事务的一部分。门禁释放前收完的行仍属于上一代。 */
    if (out.release_latch) { dispatch(&out); }
    if (hub.cmd_epoch != previous_epoch)
    {
        /* CLI 优先级低于控制任务。已取走但尚未入队的行仍由原始代次拦截。 */
        BSP_UartG0_SetEpoch(hub.cmd_epoch);
        (void)osMessageQueueReset(commands);
    }
    if (!out.release_latch) { dispatch(&out); }
    /* 低优先级读者在短临界区内取走快照，无需跨任务读取状态机。 */
    telemetry.state = (uint8_t)hub.state;
    telemetry.phase = (uint8_t)hub.phase;
    telemetry.online = hub.axis[0].online;
    telemetry.fault = (uint8_t)hub.first_fault;
    telemetry.node = hub.first_node;
    telemetry.warning = hub.warning_latched;
    telemetry.position = hub.axis[0].pos_mrad;
    telemetry.target = hub.target_pos_mrad;
    telemetry.stepper_pos = hub.axis[1].pos_001mm;
    telemetry.stepper_online = hub.axis[1].online;
    telemetry.stepper_homed = hub.axis[1].homed;
    telemetry.stepper_state = (uint8_t)hub.axis[1].state;
    telemetry.gaps = hub.axis[0].seq_gap_cnt + hub.axis[1].seq_gap_cnt;
    /* 复位只在收到可信反馈、发送门禁已成功解锁后报告成功。 */
    if (manual_disable || (got_cmd && in.cmd.kind != HUB_CMD_RESET) || out.result != HUB_OK || out.release_latch)
    {
        telemetry.result = out.result;
        telemetry.reset_done = out.release_latch && out.result == HUB_OK;
        ++telemetry.result_seq;
    }
}

static void motionCtrlTask(void *argument)
{
    (void)argument;
    HubMaster_Init(&hub, true);
    BSP_UartG0_SetEpoch(hub.cmd_epoch);
    BSP_UartG0_Start(STOP_LINE);
    if (!BSP_CanG0_Start(receive, notify))
    {
        BSP_CanG0_Trip(0U);
        notify(CAN_ALERT_RETRY);
    }
    const TickType_t period = pdMS_TO_TICKS(MASTER_PERIOD_MS);
    TickType_t wake = xTaskGetTickCount();
    TickType_t previous = wake - period;
    for (;;)
    {
        const TickType_t start = xTaskGetTickCount();
        const TickType_t elapsed = start - previous;
        const TickType_t jitter = elapsed > period ? elapsed - period : period - elapsed;
        if (jitter > telemetry.jitter_ms) { telemetry.jitter_ms = jitter; }
        previous = start;
        control_step();
        const TickType_t now = xTaskGetTickCount();
        if (now - wake >= period)
        {
            wake = now;
            ++telemetry.overruns;
        }
        vTaskDelayUntil(&wake, period);
    }
}

bool MasterTasks_Create(void)
{
    static const osThreadAttr_t safety = {.name = "canSafetyTask", .priority = osPriorityRealtime,
                                           .stack_size = MASTER_SAFETY_STACK_B};
    static const osThreadAttr_t motion = {.name = "motionCtrlTask", .priority = osPriorityAboveNormal,
                                           .stack_size = MASTER_CONTROL_STACK_B};
    disable_pending = false;
    queued_stops = 0U;
    disable_floor = 0U;
    commands = osMessageQueueNew(MASTER_COMMAND_DEPTH, sizeof(HubCommand_t), NULL);
    safety_id = osThreadNew(canSafetyTask, NULL, &safety);
    motion_id = osThreadNew(motionCtrlTask, NULL, &motion);
    return commands && safety_id && motion_id;
}

static unsigned peak(osThreadId_t id, unsigned bytes)
{
    const unsigned free_bytes = uxTaskGetStackHighWaterMark((TaskHandle_t)id) * sizeof(StackType_t);
    return 100U - free_bytes * 100U / bytes;
}

static void status(void)
{
    static char text[512];
    CanStatus_t c;
    BSP_CanG0_Status(&c);
    taskENTER_CRITICAL();
    const Telemetry_t t = telemetry;
    const HubFault_t root = first;
    const HubFault_t warn = events.warn;
    const uint32_t warnings = events.warn_count, echoes = events.echo_count;
    taskEXIT_CRITICAL();
    (void)snprintf(text, sizeof(text),
        "state=%u phase=%u online=%u pos=%d target=%ld fault=%u node=%u aux=%u at=%lu alert=%u warn=%lu/%u echo=%lu\r\n"
        "latch=%u gen=%lu offline=%u bo=%u/%lu TEC=%u REC=%u LEC=%u RF0L=%lu drop=%lu gap=%lu throttle=%lu\r\n"
        "estop=req/enq/tx/timeout %lu/%lu/%lu/%lu jitter_ms=%lu overrun=%lu uart_drop=%lu result=%u\r\n",
        t.state, t.phase, t.online, t.position, (long)t.target, t.fault, t.node, root.aux,
        (unsigned long)root.ms, t.warning, (unsigned long)warnings, (unsigned)warn.code, (unsigned long)echoes,
        (unsigned)c.latched, (unsigned long)c.gen, (unsigned)c.offline, (unsigned)c.bo, (unsigned long)c.bus_off,
        c.tec, c.rec, c.lec, (unsigned long)c.lost, (unsigned long)drops, (unsigned long)t.gaps, (unsigned long)c.throttled,
        (unsigned long)c.requested, (unsigned long)c.enqueued, (unsigned long)c.completed, (unsigned long)c.retry_timeout,
        (unsigned long)t.jitter_ms, (unsigned long)t.overruns, (unsigned long)BSP_UartG0_Drops(), (unsigned)t.result);
    (void)BSP_UartG0_Write(text);
    (void)snprintf(text, sizeof(text), "stepper online=%u state=%u homed=%u pos_001mm=%u\r\n",
                   t.stepper_online, t.stepper_state, t.stepper_homed, t.stepper_pos);
    (void)BSP_UartG0_Write(text);
    (void)snprintf(text, sizeof(text), "stack_peak_pct safety=%u control=%u cli=%u\r\n",
                   peak(safety_id, MASTER_SAFETY_STACK_B), peak(motion_id, MASTER_CONTROL_STACK_B),
                   peak(osThreadGetId(), MASTER_CLI_STACK_B));
    (void)BSP_UartG0_Write(text);
}

static bool decimal(const char **cursor, unsigned limit, unsigned *value)
{
    const char *p = *cursor;
    unsigned n = 0U;
    if (*p < '0' || *p > '9') { return false; }
    do
    {
        n = 10U * n + (unsigned)(*p++ - '0');
        if (n > limit) { return false; }
    } while (*p >= '0' && *p <= '9');
    *cursor = p;
    *value = n;
    return true;
}

static bool parse_position(const char *p, HubCommand_t *cmd)
{
    const bool negative = *p == '-';
    if (negative || *p == '+') { ++p; }
    unsigned position, velocity = 0U;
    if (!decimal(&p, MASTER_POS_LIMIT_MRAD, &position)) { return false; }
    if (*p == ' ')
    {
        ++p;
        if (!decimal(&p, MOTION_CAN_POS_MAX_CRAD_S, &velocity) ||
            (velocity && velocity < MOTION_CAN_POS_MIN_CRAD_S)) { return false; }
    }
    if (*p) { return false; }
    cmd->kind = HUB_CMD_TARGET;
    cmd->pos_mrad = negative ? -(int32_t)position : (int32_t)position;
    cmd->max_vel_crad_s = (uint16_t)velocity;
    return true;
}

static void cli_line(const char *line, uint32_t epoch)
{
    if (!strcmp(line, STOP_LINE))
    {
        notify(CLI_STOP);
        (void)BSP_UartG0_Write("estop requested\r\n");
        return;
    }
    if (!strcmp(line, "status")) { status(); return; }
    if (!strcmp(line, "disable"))
    {
        taskENTER_CRITICAL();
        disable_epoch = epoch;
        disable_pending = true;
        taskEXIT_CRITICAL();
        (void)BSP_UartG0_Write("queued\r\n");
        return;
    }
    HubCommand_t item = {.kind = HUB_CMD_NONE, .node = MOTION_CAN_NODE_FOC_G431, .epoch = epoch};
    if (!strcmp(line, "enable 1") || !strcmp(line, "enable 2")) {
        item.kind = HUB_CMD_ENABLE;
        item.node = (uint8_t)(line[7] - '0');
    }
    else if (!strcmp(line, "home 2")) { item.kind = HUB_CMD_HOME; item.node = 2U; }
    else if (!strcmp(line, "disable 1") || !strcmp(line, "disable 2")) {
        item.kind = HUB_CMD_DISABLE;
        item.node = (uint8_t)(line[8] - '0');
    }
    else if (!strncmp(line, "move 2 ", 7U)) {
        const char *p = line + 7;
        unsigned pos, freq;
        if (!decimal(&p, HUB_STROKE_001MM, &pos) || *p++ != ' ' ||
            !decimal(&p, MOTION_CAN_STEPPER_FREQ_MAX_HZ, &freq) || freq < MOTION_CAN_STEPPER_FREQ_MIN_HZ || *p) {
            (void)BSP_UartG0_Write("invalid command or range\r\n");
            return;
        }
        item.kind = HUB_CMD_MOVE;
        item.node = 2U;
        item.pos_001mm = (uint16_t)pos;
        item.freq_hz = (uint16_t)freq;
    }
    else if (!strcmp(line, "clear_estop")) { item.kind = HUB_CMD_CLEAR; }
    else if (!strcmp(line, "reset 1") || !strcmp(line, "reset 2")) {
        item.kind = HUB_CMD_RESET;
        item.node = (uint8_t)(line[6] - '0');
    }
    else if (strncmp(line, "pos 1 ", 6U) || !parse_position(line + 6, &item))
    {
        (void)BSP_UartG0_Write("invalid command or range\r\n");
        return;
    }
    const osStatus_t result = osMessageQueuePut(commands, &item, 0U, 0U);
    (void)BSP_UartG0_Write(result == osOK ? "queued\r\n" : "queue full\r\n");
}

void MasterTasks_Cli(void)
{
    char line[MASTER_UART_LINE_BYTES];
    uint32_t seen = 0U;
    for (;;)
    {
        uint32_t epoch;
        for (unsigned i = 0U; i < 16U && BSP_UartG0_ReadLine(line, sizeof(line), &epoch); ++i)
        {
            cli_line(line, epoch);
        }
        taskENTER_CRITICAL();
        const uint32_t seq = telemetry.result_seq;
        const HubResult_t result = telemetry.result;
        const bool reset_done = telemetry.reset_done;
        taskEXIT_CRITICAL();
        if (seq != seen)
        {
            static const char *const replies[] = {"accepted\r\n", "rejected\r\n", "timeout\r\n",
                                                  "reset refused\r\n", "tx failed\r\n"};
            seen = seq;
            (void)BSP_UartG0_Write(reset_done ? "reset confirmed, idle\r\n" : replies[result]);
        }
        (void)osDelay(20U);
    }
}
