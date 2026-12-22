#include "bsp_can_f4.h"

#include <stddef.h>
#include <string.h>
#include "bsp_stepper_hw.h"
#include "can.h"
#include "motion_can_proto.h"

static CanF4Rx_t rx[16];
static volatile uint8_t head, tail;
static volatile uint32_t order, fence;
static volatile bool isolated;

static bool filter(void *ctx)
{
    (void)ctx;
    CAN_FilterTypeDef f = {0};
    f.FilterMode = CAN_FILTERMODE_IDLIST;
    f.FilterScale = CAN_FILTERSCALE_16BIT;
    f.FilterActivation = ENABLE;
    f.SlaveStartFilterBank = 14U;
    f.FilterIdHigh = MOTION_CAN_ID_ESTOP << 5U;
    f.FilterIdLow = MOTION_CAN_ID_HEARTBEAT << 5U;
    f.FilterMaskIdHigh = MOTION_CAN_ID_CTRL_STEPPER << 5U;
    f.FilterMaskIdLow = MOTION_CAN_ID_RPDO1_STEPPER << 5U;
    return HAL_CAN_ConfigFilter(&hcan1, &f) == HAL_OK;
}

static bool start(void *ctx)
{
    (void)ctx;
    return HAL_CAN_Start(&hcan1) == HAL_OK;
}

static bool notify(void *ctx)
{
    (void)ctx;
    return HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING |
        CAN_IT_RX_FIFO0_OVERRUN | CAN_IT_ERROR | CAN_IT_BUSOFF) == HAL_OK;
}

bool CanF4_Start(void) { return filter(NULL) && start(NULL) && notify(NULL); }
bool CanF4_BusOff(void) { return isolated || (CAN1->ESR & CAN_ESR_BOFF); }
uint32_t CanF4_Fence(void) { return fence; }

static void flush(void *ctx)
{
    (void)ctx;
    uint32_t mask = StepperHw_Lock();
    tail = head;
    fence = ++order;
    StepperHw_Unlock(mask);
}

static void overflow(void)
{
    StepperHw_Trip(BSP_SAFETY_EVT_RX_OVERFLOW, 0U);
    flush(NULL);
}

void CanF4_RxIrq(void)
{
    /* 直接写 RFOM，不以读改写误清同时到达的 FOVR。 */
    for (unsigned i = 0; i < 3U; ++i) {
        if (CAN1->RF0R & CAN_RF0R_FOVR0) {
            CAN1->RF0R = CAN_RF0R_FOVR0;
            overflow();
        }
        if (!(CAN1->RF0R & CAN_RF0R_FMP0)) { break; }
        CAN_FIFOMailBox_TypeDef *mb = &CAN1->sFIFOMailBox[0];
        uint32_t rir = mb->RIR, lo = mb->RDLR, hi = mb->RDHR;
        CanF4Rx_t f;
        f.id = (uint16_t)(rir >> 21U);
        f.dlc = (uint8_t)(mb->RDTR & 15U);
        CAN1->RF0R = CAN_RF0R_RFOM0;
        if ((rir & (CAN_RI0R_IDE | CAN_RI0R_RTR)) || f.dlc > 8U) { continue; }
        memcpy(f.data, &lo, 4U);
        memcpy(f.data + 4, &hi, 4U);
        if (f.id == MOTION_CAN_ID_ESTOP) {
            MotionCan_EstopFrame_t e;
            if (MotionCan_DecodeEstop(f.data, f.dlc, &e) == MOTION_CAN_OK) {
                StepperHw_Trip(e.cmd == MOTION_CAN_ESTOP_LATCH ? BSP_SAFETY_EVT_ESTOP_LATCH :
                               BSP_SAFETY_EVT_SAFE_DISABLE, e.src_node);
                flush(NULL);
            }
        } else if (!isolated) {
            if ((uint8_t)(head - tail) >= 16U) { overflow(); continue; }
            f.ms = HAL_GetTick();
            f.fence = fence;
            f.order = ++order;
            rx[head & 15U] = f;
            __DMB();
            head++;
        }
    }
}

bool CanF4_Pop(CanF4Rx_t *frame)
{
    uint32_t mask = StepperHw_Lock();
    bool ok = head != tail && !isolated;
    if (ok) { *frame = rx[tail & 15U]; tail++; }
    StepperHw_Unlock(mask);
    return ok;
}

void CanF4_ErrorIrq(void)
{
    if ((CAN1->ESR & CAN_ESR_BOFF) && !isolated) {
        isolated = true;
        StepperHw_Trip(BSP_SAFETY_EVT_BUS_OFF, 0U);
        CAN1->IER = 0U;
        flush(NULL);
    }
    CAN1->MSR = CAN_MSR_ERRI;
}

static CanF4TxSnapshot_t sample(void *ctx)
{
    (void)ctx;
    uint32_t tsr = CAN1->TSR;
    CanF4TxSnapshot_t s = {0};
    s.tme_mask = (uint8_t)((tsr >> 26U) & 7U);
    for (unsigned i = 0; i < 3U; ++i) {
        s.rqcp_mask |= (uint8_t)(((tsr >> (8U * i)) & 1U) << i);
        s.txok_mask |= (uint8_t)(((tsr >> (8U * i + 1U)) & 1U) << i);
    }
    return s;
}

static void clear_done(void *ctx, uint8_t mask)
{
    (void)ctx;
    CAN1->TSR = (mask & 1U) | ((mask & 2U) << 7U) | ((mask & 4U) << 14U);
}

/* 采样后旧请求可能刚完成。只占用 RQCP 已核销的邮箱，禁止 CODE 复用未结账槽。 */
static int8_t submit(void *ctx, const CanF4TxFrame_t *f)
{
    (void)ctx;
    uint32_t tsr = CAN1->TSR;
    for (unsigned i = 0; i < 3U && !CanF4_BusOff(); ++i) {
        if ((tsr & (CAN_TSR_TME0 << i)) && !(tsr & (1UL << (8U * i)))) {
            CAN_TxMailBox_TypeDef *mb = &CAN1->sTxMailBox[i];
            uint32_t lo, hi;
            memcpy(&lo, f->data, 4U);
            memcpy(&hi, f->data + 4, 4U);
            mb->TDTR = f->dlc;
            mb->TDLR = lo;
            mb->TDHR = hi;
            mb->TIR = ((uint32_t)f->id << 21U) | CAN_TI0R_TXRQ;
            return (int8_t)i;
        }
    }
    return -1;
}

static void abort_all(void *ctx)
{
    (void)ctx;
    CAN1->TSR = CAN_TSR_ABRQ0 | CAN_TSR_ABRQ1 | CAN_TSR_ABRQ2;
}

static uint8_t pending(void *ctx)
{
    (void)ctx;
    return (uint8_t)((CAN1->RF0R & CAN_RF0R_FMP0) + (CAN1->RF1R & CAN_RF1R_FMP1));
}

static bool discard(void *ctx)
{
    (void)ctx;
    CAN_RxHeaderTypeDef h;
    uint8_t data[8];
    uint32_t fifo = (CAN1->RF0R & CAN_RF0R_FMP0) ? CAN_RX_FIFO0 : CAN_RX_FIFO1;
    return HAL_CAN_GetRxMessage(&hcan1, fifo, &h, data) == HAL_OK;
}

static bool stop(void *ctx) { (void)ctx; CAN1->IER = 0U; return HAL_CAN_Stop(&hcan1) == HAL_OK; }
static bool deinit(void *ctx) { (void)ctx; return HAL_CAN_DeInit(&hcan1) == HAL_OK; }
static bool init(void *ctx) { (void)ctx; return HAL_CAN_Init(&hcan1) == HAL_OK; }
static bool reset(void *ctx)
{
    (void)ctx;
    __HAL_RCC_CAN1_FORCE_RESET();
    __DSB();
    __HAL_RCC_CAN1_RELEASE_RESET();
    hcan1.State = HAL_CAN_STATE_RESET;
    return (RCC->APB1RSTR & RCC_APB1RSTR_CAN1RST) == 0U;
}
static bool bus_off(void *ctx) { (void)ctx; return (CAN1->ESR & CAN_ESR_BOFF) != 0U; }

static const CanF4Port_t port = {
    NULL, sample, clear_done, submit, abort_all, pending, discard, stop, deinit,
    reset, init, filter, start, notify, bus_off, flush
};

void CanF4_Poll(CanF4Core_t *core, uint32_t now)
{
    if (!isolated && bus_off(NULL)) { CanF4_ErrorIrq(); }
    if (!isolated) { return; }
    CanF4HwStatus_t status = {true, sample(NULL).tme_mask, hcan1.State == HAL_CAN_STATE_LISTENING};
    if (CanF4Core_PollBusOff(core, &port, &status, now) == CAN_F4_POLL_RECOVERED) {
        isolated = false;
        if (bus_off(NULL)) { CanF4_ErrorIrq(); }
    }
}

bool CanF4_Send(CanF4Core_t *core, const uint8_t *pdo)
{
    if (isolated) { return false; }
    uint32_t throttled = core->tpdo_throttled_cnt;
    CanF4Core_ServiceTx(core, &port, pdo, pdo != NULL);
    return pdo && core->tpdo_in_flight && throttled == core->tpdo_throttled_cnt;
}
