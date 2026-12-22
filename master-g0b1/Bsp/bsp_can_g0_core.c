#include "bsp_can_g0_core.h"
#include "motion_can_proto.h"

#include <string.h>

#define CAN_QUEUE_FULL (1UL << 21U)
#define CAN_PSR_BUS_OFF (1UL << 7U)
#define CAN_SLOT_MASK 7U

void CanCore_Init(CanCore_t *c)
{
    *c = (CanCore_t){.last_lec = 7U};
}

unsigned CanCore_Free(const CanCore_t *c)
{
    unsigned free_count = CAN_CORE_SLOTS;
    for (unsigned i = 0U; i < CAN_CORE_SLOTS; ++i)
    {
        if (c->occupied & (1U << i)) { --free_count; }
    }
    return free_count;
}

bool CanCore_Offline(const CanCore_t *c)
{
    return c->bo != CAN_BO_NONE && c->bo != CAN_LINK_RECOVERED;
}

bool CanCore_Quiet(const CanCore_t *c)
{
    return !c->occupied && !c->submitting && !c->cancel_ordinary && !c->estop_tx_pending && !CanCore_Offline(c);
}

void CanCore_CancelOrdinary(CanCore_t *c)
{
    c->cancel_ordinary = true;
}

void CanCore_Trip(CanCore_t *c, uint8_t source)
{
    c->safety_latch = true;
    ++c->fault_gen;
    ++c->estop_requested_cnt;
    CanCore_CancelOrdinary(c);
    for (unsigned i = 0U; i < CAN_CORE_SLOTS; ++i)
    {
        if (c->tx_slots[i].kind == CAN_SLOT_ESTOP) { return; }
    }
    if (!c->estop_tx_pending) { c->estop_src = source; }
    c->estop_tx_pending = true;
}

static void finish(CanCore_t *c, const CanSlot_t *slot, bool sent)
{
    if (slot->kind == CAN_SLOT_ESTOP)
    {
        /* 在途时取消仍可能成功发出，两位同置只计一次。 */
        if (sent) { ++c->estop_tx_completed_cnt; }
        else { c->estop_tx_pending = true; }
    }
    else if (slot->kind == CAN_SLOT_MGMT)
    {
        c->done.gen = slot->tx_gen;
        c->done.token = slot->token;
        c->done.sent = sent && !slot->abort_requested && !c->cancel_ordinary;
    }
}

static void sync_tx_slots(CanCore_t *c, const CanPort_t *port, CanTxSnapshot_t s)
{
    uint8_t cancel = 0U;
    bool ordinary = false;
    c->occupied = (s.brp | s.bar) & CAN_SLOT_MASK;
    for (unsigned i = 0U; i < CAN_CORE_SLOTS; ++i)
    {
        CanSlot_t *slot = &c->tx_slots[i];
        const uint8_t bit = (uint8_t)(1U << i);
        if (slot->kind == CAN_SLOT_EMPTY) { continue; }
        /* 新增请求可能仍在扫描中。仅凭 pending 为零不能释放软件槽。 */
        if (!(c->occupied & bit) && ((s.bto | s.bcf) & bit))
        {
            finish(c, slot, (s.bto & bit) != 0U);
            *slot = (CanSlot_t){.kind = CAN_SLOT_EMPTY};
            continue;
        }
        c->occupied |= bit;
        if (slot->kind != CAN_SLOT_ESTOP)
        {
            ordinary = true;
            if ((c->cancel_ordinary || slot->retired) && !slot->abort_requested && (s.brp & bit)) { cancel |= bit; }
        }
    }
    if (!ordinary) { c->cancel_ordinary = false; }
    if (cancel && port->abort(port->ctx, cancel))
    {
        for (unsigned i = 0U; i < CAN_CORE_SLOTS; ++i)
        {
            if (cancel & (1U << i)) { c->tx_slots[i].abort_requested = true; }
        }
    }
}

static bool enqueue(CanCore_t *c, const CanPort_t *port, CanTxSnapshot_t s,
                    const CanRequest_t *tx, CanSlotKind_t kind)
{
    unsigned index = (s.fqs >> 16U) & 3U;
    if ((s.fqs & CAN_QUEUE_FULL) || index >= CAN_CORE_SLOTS || (c->occupied & (1U << index)) ||
        CanCore_Offline(c) || tx->gen != c->fault_gen) { return false; }
    for (unsigned i = 0U; i < CAN_CORE_SLOTS; ++i)
    {
        if (c->tx_slots[i].kind != CAN_SLOT_EMPTY && c->tx_slots[i].can_id == tx->id) { return false; }
    }
    const uint8_t mask = port->submit(port->ctx, tx);
    if (!mask) { return false; }
    /* 以实际提交槽为准，不能由上次写指针推算下一槽。 */
    for (index = 0U; index < CAN_CORE_SLOTS; ++index)
    {
        if (mask == (1U << index) && !(mask & c->occupied))
        {
            c->occupied |= mask;
            c->tx_slots[index] = (CanSlot_t){.kind = kind, .can_id = tx->id, .tx_gen = tx->gen, .token = tx->token};
            return true;
        }
    }
    CanCore_Trip(c, 0U);
    return false;
}

static bool allowed_management(const CanCore_t *c, const CanRequest_t *tx)
{
    if (tx->id == MOTION_CAN_ID_ESTOP)
    {
        return tx->dlc == MOTION_CAN_DLC_ESTOP && tx->data[0] == MOTION_CAN_ESTOP_SAFE_DISABLE && !c->occupied;
    }
    if ((tx->id != MOTION_CAN_ID_CTRL_FOC && tx->id != MOTION_CAN_ID_CTRL_STEPPER) ||
        tx->dlc != MOTION_CAN_DLC_CTRL) { return false; }
    if (c->safety_latch) { return tx->data[0] == MOTION_CAN_CTRL_FAULT_RESET && !c->occupied; }
    return (tx->id == MOTION_CAN_ID_CTRL_STEPPER && tx->data[0] == MOTION_CAN_CTRL_HOMING) ||
           tx->data[0] == MOTION_CAN_CTRL_SET_MODE || tx->data[0] == MOTION_CAN_CTRL_ENABLE ||
           tx->data[0] == MOTION_CAN_CTRL_DISABLE || tx->data[0] == MOTION_CAN_CTRL_QUICK_STOP;
}

bool CanCore_TrySend(CanCore_t *c, const CanPort_t *port, const CanRequest_t *tx)
{
    if (c->submitting || !tx || !tx->data) { return false; }
    c->submitting = true;
    const CanTxSnapshot_t s = port->sample_tx(port->ctx);
    /* 单轴管理帧可抢在旧运动帧之前发出。失能时撤销本轴旧槽，
       扫描尚未完成则持续跟踪，硬件结案前拒绝重新使能或回零。 */
    bool blocked = false;
    if ((tx->id == MOTION_CAN_ID_CTRL_FOC || tx->id == MOTION_CAN_ID_CTRL_STEPPER) &&
        tx->dlc == MOTION_CAN_DLC_CTRL && tx->gen == c->fault_gen) {
        uint16_t pdo = tx->id == MOTION_CAN_ID_CTRL_FOC ? MOTION_CAN_ID_RPDO2_POS_FOC : MOTION_CAN_ID_RPDO1_STEPPER;
        for (unsigned i = 0; i < CAN_CORE_SLOTS; ++i) {
            CanSlot_t *slot = &c->tx_slots[i];
            if (slot->kind != CAN_SLOT_NORMAL || slot->can_id != pdo) { continue; }
            if (tx->data[0] == MOTION_CAN_CTRL_DISABLE) { slot->retired = true; }
            else if (tx->data[0] == MOTION_CAN_CTRL_ENABLE || tx->data[0] == MOTION_CAN_CTRL_HOMING) {
                blocked = true;
            }
        }
    }
    sync_tx_slots(c, port, s);
    const bool normal = tx->id == MOTION_CAN_ID_RPDO2_POS_FOC || tx->id == MOTION_CAN_ID_RPDO1_STEPPER ||
                        tx->id == MOTION_CAN_ID_HEARTBEAT;
    const uint8_t dlc = (tx->id == MOTION_CAN_ID_HEARTBEAT) ? MOTION_CAN_DLC_HEARTBEAT : MOTION_CAN_DLC_PDO;
    const bool heartbeat = tx->id == MOTION_CAN_ID_HEARTBEAT;
    const bool allowed = normal ? ((!c->safety_latch || heartbeat) && tx->dlc == dlc) : allowed_management(c, tx);
    const bool sent = allowed && !blocked && !c->cancel_ordinary && !c->estop_tx_pending && CanCore_Free(c) >= 2U &&
                      enqueue(c, port, s, tx, normal ? CAN_SLOT_NORMAL : CAN_SLOT_MGMT);
    if (normal && !sent) { ++c->tx_normal_throttled_cnt; }
    c->submitting = false;
    return sent;
}

void CanCore_Service(CanCore_t *c, const CanPort_t *port)
{
    if (c->submitting) { return; }
    c->submitting = true;
    const CanTxSnapshot_t s = port->sample_tx(port->ctx);
    sync_tx_slots(c, port, s);
    if (c->estop_tx_pending && !CanCore_Offline(c))
    {
        const uint8_t data[8] = {MOTION_CAN_ESTOP_LATCH, c->estop_src};
        const CanRequest_t tx = {.id = MOTION_CAN_ID_ESTOP, .dlc = MOTION_CAN_DLC_ESTOP,
                                 .gen = c->fault_gen, .data = data};
        if (enqueue(c, port, s, &tx, CAN_SLOT_ESTOP))
        {
            c->estop_tx_pending = false;
            ++c->estop_enqueued_cnt;
        }
    }
    c->submitting = false;
}

void CanCore_AbortTimeout(CanCore_t *c)
{
    if (c->estop_tx_pending) { ++c->estop_abort_timeout_cnt; }
}

bool CanCore_Release(CanCore_t *c, uint32_t gen)
{
    if (!c->safety_latch || !CanCore_Quiet(c) || gen != c->fault_gen) { return false; }
    c->safety_latch = false;
    c->bo = CAN_BO_NONE;
    return true;
}

void CanCore_SampleErrorCounters(CanCore_t *c, CanReadStatus_t read_status, void *ctx, uint32_t now_ms)
{
    uint32_t ecr = 0U;
    const uint32_t psr = read_status(ctx, &ecr);
    c->tec = (uint8_t)ecr;
    c->rec = (uint8_t)((ecr >> 8U) & 127U);
    if ((psr & 7U) != 7U) { c->last_lec = (uint8_t)(psr & 7U); }
    if ((psr & CAN_PSR_BUS_OFF) && !CanCore_Offline(c))
    {
        c->bo = CAN_BO_ENTER;
        c->bo_since_ms = now_ms;
        ++c->bus_off_cnt;
        c->recovery_started = false;
        CanCore_Trip(c, 0U);
    }
    else if (!(psr & CAN_PSR_BUS_OFF) && c->bo == CAN_BO_RECOVERING && c->recovery_started)
    {
        c->bo = CAN_LINK_RECOVERED;
    }
}

CanRecovery_t CanCore_PollRecovery(CanCore_t *c, uint32_t now_ms)
{
    if (c->bo == CAN_BO_ENTER) { c->bo = CAN_BO_BACKOFF; }
    if (c->bo == CAN_BO_BACKOFF && now_ms - c->bo_since_ms >= CAN_CORE_BACKOFF_MS)
    {
        c->bo = CAN_BO_RECOVERING;
        c->reset_required = c->occupied != 0U;
    }
    if (c->bo != CAN_BO_RECOVERING || c->recovery_started) { return CAN_RECOVER_WAIT; }
    return c->reset_required ? CAN_RECOVER_RESET : CAN_RECOVER_CLEAR_INIT;
}

void CanCore_RecoveryStarted(CanCore_t *c)
{
    if (c->bo != CAN_BO_RECOVERING || c->recovery_started) { return; }
    if (c->reset_required)
    {
        /* 只有外设重置确认之后才丢弃仍占槽的旧事务，补发急停。 */
        memset(c->tx_slots, 0, sizeof(c->tx_slots));
        c->occupied = 0U;
        c->estop_tx_pending = true;
    }
    c->done.token = 0U;
    c->cancel_ordinary = false;
    c->recovery_started = true;
}
