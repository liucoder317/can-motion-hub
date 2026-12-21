#include "bsp_can_g0.h"
#include "fdcan.h"
#include "motion_can_proto.h"

static CanCore_t core;
static CanReceive_t receive_frame;
static CanNotify_t wake_safety;
static uint8_t rx_raw[64];
static volatile uint32_t alerts;
static uint32_t lost_count, completion_ms;
static volatile bool running;

static uint32_t enter(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    return mask;
}

/* 将空闲排母 P1-2 (PA15) 配成急停提交打点脚：0x000 入硬件发送槽拉高，清除/解锁拉低。 */
static void init_estop_tp(void)
{
    GPIO_InitTypeDef tp = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);
    tp.Pin = GPIO_PIN_15;
    tp.Mode = GPIO_MODE_OUTPUT_PP;
    tp.Pull = GPIO_NOPULL;
    tp.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOA, &tp);
}

static void set_estop_tp(bool high)
{
    GPIOA->BSRR = high ? (uint32_t)GPIO_PIN_15 : ((uint32_t)GPIO_PIN_15 << 16U);
}

uint32_t BSP_CanG0_NowMs(void)
{
    return HAL_GetTick();
}

static CanTxSnapshot_t sample_tx(void *ctx)
{
    CanTxSnapshot_t s;
    (void)ctx;
    s.bar = (uint8_t)FDCAN1->TXBAR;
    s.brp = (uint8_t)FDCAN1->TXBRP;
    s.bto = (uint8_t)FDCAN1->TXBTO;
    s.bcf = (uint8_t)FDCAN1->TXBCF;
    s.fqs = FDCAN1->TXFQS;
    return s;
}

static uint8_t submit(void *ctx, const CanRequest_t *tx)
{
    FDCAN_TxHeaderTypeDef header = {0};
    (void)ctx;
    header.Identifier = tx->id;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = tx->dlc;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    if ((FDCAN1->CCCR & FDCAN_CCCR_INIT) ||
        HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, tx->data) != HAL_OK) { return 0U; }
    if (tx->id == MOTION_CAN_ID_ESTOP && tx->dlc >= 1U)
    {
        if (tx->data[0] == MOTION_CAN_ESTOP_LATCH) { set_estop_tp(true); }
        else if (tx->data[0] == MOTION_CAN_ESTOP_SAFE_DISABLE) { set_estop_tp(false); }
    }
    return (uint8_t)HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1);
}

static bool cancel(void *ctx, uint8_t mask)
{
    (void)ctx;
    return mask != 0U && HAL_FDCAN_AbortTxRequest(&hfdcan1, mask) == HAL_OK;
}

static const CanPort_t port = {NULL, sample_tx, submit, cancel};

static bool configure(void)
{
    static const uint16_t ids[] = {MOTION_CAN_ID_EMCY_FOC, MOTION_CAN_ID_EMCY_STEPPER,
                                    MOTION_CAN_ID_TPDO1_FOC, MOTION_CAN_ID_TPDO1_STEPPER};
    FDCAN_FilterTypeDef filter = {0};
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterType = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID2 = 0x7FFU;
    for (unsigned i = 0U; i < sizeof(ids) / sizeof(ids[0]); ++i)
    {
        filter.FilterIndex = i;
        filter.FilterID1 = ids[i];
        if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK) { return false; }
    }
    return HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                        FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK &&
           HAL_FDCAN_ConfigRxFifoOverwrite(&hfdcan1, FDCAN_RX_FIFO0, FDCAN_RX_FIFO_BLOCKING) == HAL_OK &&
           HAL_FDCAN_ConfigInterruptLines(&hfdcan1, FDCAN_IT_GROUP_RX_FIFO0 | FDCAN_IT_GROUP_PROTOCOL_ERROR,
                                          FDCAN_INTERRUPT_LINE0) == HAL_OK &&
           HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                          FDCAN_IT_RX_FIFO0_MESSAGE_LOST | FDCAN_IT_BUS_OFF, 0U) == HAL_OK &&
           HAL_FDCAN_Start(&hfdcan1) == HAL_OK;
}

bool BSP_CanG0_Start(CanReceive_t receive, CanNotify_t notify)
{
    if (!receive || !notify || running || hfdcan1.Init.TxFifoQueueMode != FDCAN_TX_QUEUE_OPERATION) { return false; }
    NVIC_DisableIRQ(TIM16_FDCAN_IT0_IRQn);
    init_estop_tp();
    CanCore_Init(&core);
    receive_frame = receive;
    wake_safety = notify;
    NVIC_ClearPendingIRQ(TIM16_FDCAN_IT0_IRQn);
    running = configure();
    if (running) { NVIC_EnableIRQ(TIM16_FDCAN_IT0_IRQn); }
    return running;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *handle, uint32_t flags)
{
    uint32_t pending = 0U;
    if (handle != &hfdcan1 || !running) { return; }
    if (flags & FDCAN_IT_RX_FIFO0_MESSAGE_LOST)
    {
        ++lost_count;
        pending |= CAN_ALERT_LOST;
    }
    for (unsigned n = 0U; n < 3U && HAL_FDCAN_GetRxFifoFillLevel(handle, FDCAN_RX_FIFO0); ++n)
    {
        FDCAN_RxHeaderTypeDef h;
        const uint32_t ms = BSP_CanG0_NowMs();
        if (HAL_FDCAN_GetRxMessage(handle, FDCAN_RX_FIFO0, &h, rx_raw) != HAL_OK) { break; }
        if (h.IdType != FDCAN_STANDARD_ID || h.RxFrameType != FDCAN_DATA_FRAME || h.FDFormat != FDCAN_CLASSIC_CAN)
        {
            continue;
        }
        const bool emcy = h.Identifier == MOTION_CAN_ID_EMCY_FOC || h.Identifier == MOTION_CAN_ID_EMCY_STEPPER;
        const bool pdo = h.Identifier == MOTION_CAN_ID_TPDO1_FOC || h.Identifier == MOTION_CAN_ID_TPDO1_STEPPER;
        if (!((emcy && h.DataLength == FDCAN_DLC_BYTES_4) || (pdo && h.DataLength == FDCAN_DLC_BYTES_8))) { continue; }
        if (pdo && CanCore_Offline(&core)) { continue; }
        if (receive_frame((uint16_t)h.Identifier, (uint8_t)h.DataLength, rx_raw, ms, core.fault_gen, core.safety_latch))
        {
            pending |= CAN_ALERT_FATAL;
        }
    }
    if (pending)
    {
        alerts |= pending;
        wake_safety(pending);
    }
}

/* 读取协议状态会清除上次错误码。中断、周期采样和遥测共享这一条路径。 */
static uint32_t read_status(void *ctx, uint32_t *ecr)
{
    (void)ctx;
    *ecr = FDCAN1->ECR;
    return FDCAN1->PSR;
}

static void sample_errors(void)
{
    const uint32_t mask = enter();
    const CanBoState_t before = core.bo;
    CanCore_SampleErrorCounters(&core, read_status, NULL, BSP_CanG0_NowMs());
    const bool entered = core.bo == CAN_BO_ENTER && before != CAN_BO_ENTER;
    const bool recovered = core.bo == CAN_LINK_RECOVERED && before == CAN_BO_RECOVERING;
    if (entered) { alerts |= CAN_ALERT_BO; }
    __set_PRIMASK(mask);
    if (entered || recovered) { wake_safety(entered ? CAN_ALERT_BO : CAN_ALERT_RETRY); }
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *handle, uint32_t flags)
{
    if (handle == &hfdcan1 && running && (flags & FDCAN_IT_BUS_OFF)) { sample_errors(); }
}

/* 调用方同时取走应用层首故障槽。通知仅用于唤醒，不能替代粘性事件。 */
uint32_t BSP_CanG0_TakeAlerts(void)
{
    const uint32_t mask = enter();
    const uint32_t pending = alerts;
    alerts = 0U;
    __set_PRIMASK(mask);
    return pending;
}

void BSP_CanG0_Trip(uint8_t source)
{
    const uint32_t mask = enter();
    CanCore_Trip(&core, source);
    __set_PRIMASK(mask);
}

/* 提交和轮询都能观察到管理帧完成。只在首次确认时记时。 */
static void record_completion(uint32_t old_token)
{
    if (old_token != core.done.token) { completion_ms = BSP_CanG0_NowMs(); }
}

static bool service(void)
{
    const uint32_t mask = enter();
    const uint32_t token = core.done.token;
    if (running) { CanCore_Service(&core, &port); }
    record_completion(token);
    const bool retry = running && core.estop_tx_pending && !CanCore_Offline(&core);
    __set_PRIMASK(mask);
    return retry;
}

void BSP_CanG0_SendEstopUrgent(void)
{
    /* 计时器以 1 MHz 计数，周期 1000 us。每次尝试之间保持中断开放。 */
    const uint32_t start = TIM14->CNT;
    for (uint32_t due = 0U; due <= CAN_CORE_ABORT_WINDOW_US; due += CAN_CORE_RETRY_US)
    {
        if (!service()) { return; }
        if (due == CAN_CORE_ABORT_WINDOW_US) { break; }
        for (unsigned guard = 0U; guard < 4096U; ++guard)
        {
            const uint32_t now = TIM14->CNT;
            const uint32_t elapsed = (now >= start ? now : now + 1000U) - start;
            if (elapsed >= due + CAN_CORE_RETRY_US) { break; }
        }
    }
    const uint32_t mask = enter();
    CanCore_AbortTimeout(&core);
    __set_PRIMASK(mask);
}

void BSP_CanG0_CancelOrdinary(void)
{
    const uint32_t mask = enter();
    CanCore_CancelOrdinary(&core);
    __set_PRIMASK(mask);
    (void)service();
}

bool BSP_CanG0_TrySend(const CanRequest_t *request)
{
    const uint32_t mask = enter();
    const uint32_t token = core.done.token;
    const bool ok = running && !alerts && CanCore_TrySend(&core, &port, request);
    record_completion(token);
    __set_PRIMASK(mask);
    return ok;
}

bool BSP_CanG0_Release(uint32_t gen)
{
    const uint32_t mask = enter();
    const bool ok = running && !alerts && CanCore_Release(&core, gen);
    if (ok) { set_estop_tp(false); }
    __set_PRIMASK(mask);
    return ok;
}

void BSP_CanG0_Poll(void)
{
    if (running)
    {
        sample_errors();
        if (service()) { wake_safety(CAN_ALERT_RETRY); }
    }
    uint32_t mask = enter();
    const CanRecovery_t action = CanCore_PollRecovery(&core, BSP_CanG0_NowMs());
    if (action == CAN_RECOVER_RESET) { running = false; }
    __set_PRIMASK(mask);
    if (action == CAN_RECOVER_WAIT) { return; }
    if (action == CAN_RECOVER_RESET)
    {
        /* 仅屏蔽本外设。旧请求无法确认撤销时必须重置，再配置消息内存与过滤器。 */
        NVIC_DisableIRQ(TIM16_FDCAN_IT0_IRQn);
        __HAL_RCC_FDCAN_FORCE_RESET();
        __DSB();
        __HAL_RCC_FDCAN_RELEASE_RESET();
        NVIC_ClearPendingIRQ(TIM16_FDCAN_IT0_IRQn);
        if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK || !configure()) { return; }
    }
    else { FDCAN1->CCCR &= ~FDCAN_CCCR_INIT; }
    mask = enter();
    CanCore_RecoveryStarted(&core);
    running = true;
    __set_PRIMASK(mask);
    if (action == CAN_RECOVER_RESET) { NVIC_EnableIRQ(TIM16_FDCAN_IT0_IRQn); }
    /* 下一次协议状态采样确认恢复；软件锁存和待补发急停继续有效。 */
}

void BSP_CanG0_Status(CanStatus_t *s)
{
    const uint32_t mask = enter();
    s->gen = core.fault_gen;
    s->latched = core.safety_latch;
    s->offline = !running || CanCore_Offline(&core);
    s->quiet = running && !alerts && CanCore_Quiet(&core);
    s->token = core.done.token;
    s->done_gen = core.done.gen;
    s->done_ms = completion_ms;
    s->sent = core.done.sent;
    s->bo = core.bo;
    s->tec = core.tec;
    s->rec = core.rec;
    s->lec = core.last_lec;
    s->lost = lost_count;
    s->bus_off = core.bus_off_cnt;
    s->throttled = core.tx_normal_throttled_cnt;
    s->requested = core.estop_requested_cnt;
    s->enqueued = core.estop_enqueued_cnt;
    s->completed = core.estop_tx_completed_cnt;
    s->retry_timeout = core.estop_abort_timeout_cnt;
    __set_PRIMASK(mask);
}

void BSP_CanG0_Panic(void)
{
    /* 调度器已不可用。只试一次当前空槽，绝不等待或调用常规发送路径。 */
    if (!running || core.submitting || (FDCAN1->CCCR & FDCAN_CCCR_INIT)) { return; }
    const uint32_t fqs = FDCAN1->TXFQS;
    const unsigned index = (fqs & FDCAN_TXFQS_TFQPI) >> FDCAN_TXFQS_TFQPI_Pos;
    if ((fqs & FDCAN_TXFQS_TFQF) || index >= CAN_CORE_SLOTS) { return; }
    const uint32_t bit = 1UL << index;
    if ((core.occupied | FDCAN1->TXBRP | FDCAN1->TXBAR) & bit) { return; }
    /* 固定布局，每槽两个头字加十六个数据字。 */
    volatile uint32_t *slot = (volatile uint32_t *)hfdcan1.msgRam.TxFIFOQSA + index * 18U;
    slot[0] = 0U;
    slot[1] = FDCAN_DLC_BYTES_2 << 16U;
    slot[2] = MOTION_CAN_ESTOP_LATCH;
    __DSB();
    FDCAN1->TXBAR = bit;
    __DSB();
}
