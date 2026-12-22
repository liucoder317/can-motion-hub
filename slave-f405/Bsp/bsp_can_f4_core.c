#include "bsp_can_f4_core.h"

#include <stddef.h>
#include <string.h>

static uint8_t can_f4_popcount3(uint8_t mask)
{
    uint8_t cnt = 0U;
    if ((mask & 0x01U) != 0U)
    {
        cnt++;
    }
    if ((mask & 0x02U) != 0U)
    {
        cnt++;
    }
    if ((mask & 0x04U) != 0U)
    {
        cnt++;
    }
    return cnt;
}

static bool can_f4_find_first_pending_emcy(uint16_t mask, uint8_t *slot_out)
{
    uint8_t i;

    if ((mask == 0U) || (slot_out == NULL))
    {
        return false;
    }
    for (i = 0U; i < CAN_F4_EMCY_SLOTS; ++i)
    {
        if ((mask & (uint16_t)(1U << i)) != 0U)
        {
            *slot_out = i;
            return true;
        }
    }
    return false;
}

static void can_f4_enter_bo_internal(CanF4Core_t *c, uint32_t now_ms)
{
    c->bo_state = CAN_F4_BO_ENTER;
    c->bo_since_ms = now_ms;
    c->emcy_in_flight = false;
    c->tpdo_in_flight = false;
    c->bus_off_cnt++;
}

static void can_f4_backoff_retry_reset(CanF4Core_t *c, uint32_t now_ms)
{
    c->bo_state = CAN_F4_BO_BACKOFF;
    c->bo_since_ms = now_ms;
    c->reset_required = true;
    c->bo_step_fail_cnt++;
}

static void can_f4_finish_recovery(CanF4Core_t *c, const CanF4Port_t *port,
                                   bool used_reset)
{
    if ((port != NULL) && (port->flush_soft_rx != NULL))
    {
        port->flush_soft_rx(port->ctx);
    }
    c->emcy_in_flight = false;
    c->tpdo_in_flight = false;
    c->reset_required = false;
    c->rx_order_gate++;
    c->bo_state = CAN_F4_BO_RECOVERED;
    if (used_reset)
    {
        c->bo_reset_ok_cnt++;
    }
    else
    {
        c->bo_restart_ok_cnt++;
    }
}

void CanF4Core_Init(CanF4Core_t *c)
{
    if (c == NULL)
    {
        return;
    }
    memset(c, 0, sizeof(*c));
    c->bo_state = CAN_F4_BO_NONE;
}

uint8_t CanF4Core_EmcySlotFromFault(uint8_t fault_code)
{
    if ((fault_code >= 0x01U) && (fault_code <= 0x0FU))
    {
        return (uint8_t)(fault_code - 1U);
    }
    return (uint8_t)(CAN_F4_EMCY_SLOTS - 1U);
}

bool CanF4Core_QueueEmcy(CanF4Core_t *c, uint8_t fault_code,
                         uint8_t severity, uint16_t aux_value)
{
    uint8_t slot;

    if ((c == NULL) || (fault_code == 0U))
    {
        return false;
    }
    slot = CanF4Core_EmcySlotFromFault(fault_code);
    c->emcy_slots[slot].fault_code = fault_code;
    c->emcy_slots[slot].severity = severity;
    c->emcy_slots[slot].aux_value = aux_value;
    c->pending_emcy_mask |= (uint16_t)(1U << slot);
    return true;
}

bool CanF4Core_HasPendingEmcy(const CanF4Core_t *c)
{
    if (c == NULL)
    {
        return false;
    }
    return (c->pending_emcy_mask != 0U) || c->emcy_in_flight;
}

bool CanF4Core_IsOffline(const CanF4Core_t *c)
{
    if (c == NULL)
    {
        return true;
    }
    return (c->bo_state == CAN_F4_BO_ENTER) || (c->bo_state == CAN_F4_BO_BACKOFF);
}

bool CanF4Core_IsBusOffRecovered(const CanF4Core_t *c)
{
    if (c == NULL)
    {
        return false;
    }
    return (c->bo_state == CAN_F4_BO_RECOVERED);
}

bool CanF4Core_AckRecovered(CanF4Core_t *c)
{
    if ((c == NULL) || (c->bo_state != CAN_F4_BO_RECOVERED))
    {
        return false;
    }
    c->bo_state = CAN_F4_BO_NONE;
    return true;
}

void CanF4Core_ProcessTxConfirm(CanF4Core_t *c, const CanF4TxSnapshot_t *snap)
{
    if ((c == NULL) || (snap == NULL))
    {
        return;
    }
    if (c->emcy_in_flight)
    {
        uint8_t mb_bit = (uint8_t)(1U << c->emcy_mailbox);
        if ((snap->rqcp_mask & mb_bit) != 0U)
        {
            c->emcy_in_flight = false;
            if ((snap->txok_mask & mb_bit) != 0U)
            {
                c->pending_emcy_mask &= (uint16_t)(~(1U << c->emcy_inflight_slot));
                c->emcy_tx_ok_cnt++;
            }
            else
            {
                c->emcy_tx_fail_cnt++;
            }
        }
    }
    if (c->tpdo_in_flight)
    {
        uint8_t mb_bit = (uint8_t)(1U << c->tpdo_mailbox);
        if ((snap->rqcp_mask & mb_bit) != 0U)
        {
            c->tpdo_in_flight = false;
            if ((snap->txok_mask & mb_bit) != 0U)
            {
                c->tpdo_tx_ok_cnt++;
            }
            else
            {
                c->tpdo_tx_fail_cnt++;
            }
        }
    }
}

bool CanF4Core_DrainHwRxFifos(const CanF4Port_t *port)
{
    uint8_t i;

    if ((port == NULL) || (port->hw_rx_pending == NULL) || (port->hw_rx_pop_discard == NULL))
    {
        return false;
    }

    for (i = 0U; i < CAN_F4_RX_DRAIN_MAX; ++i)
    {
        if (port->hw_rx_pending(port->ctx) == 0U)
        {
            return true;
        }
        if (!port->hw_rx_pop_discard(port->ctx))
        {
            return false;
        }
    }

    return (port->hw_rx_pending(port->ctx) == 0U);
}

void CanF4Core_ServiceTx(CanF4Core_t *c, const CanF4Port_t *port,
                         const uint8_t *tpdo_data8, bool send_tpdo)
{
    CanF4TxSnapshot_t snap;
    uint8_t free_cnt;

    if ((c == NULL) || (port == NULL) || (port->sample_tx == NULL))
    {
        return;
    }

    snap = port->sample_tx(port->ctx);
    CanF4Core_ProcessTxConfirm(c, &snap);

    if ((snap.rqcp_mask != 0U) && (port->clear_rqcp != NULL))
    {
        port->clear_rqcp(port->ctx, (uint8_t)(snap.rqcp_mask & CAN_F4_TME_ALL_EMPTY));
    }

    if (CanF4Core_IsOffline(c) || (port->submit_tx == NULL))
    {
        return;
    }

    free_cnt = can_f4_popcount3((uint8_t)(snap.tme_mask & CAN_F4_TME_ALL_EMPTY));

    /* 优先发送 0x082 EMCY：同拍最多 1 帧在途，有 >= 1 空邮箱即允许入箱 */
    if ((!c->emcy_in_flight) && (c->pending_emcy_mask != 0U) && (free_cnt >= 1U))
    {
        uint8_t slot = 0U;
        if (can_f4_find_first_pending_emcy(c->pending_emcy_mask, &slot))
        {
            CanF4TxFrame_t frame;
            int8_t mb;

            memset(&frame, 0, sizeof(frame));
            frame.id = CAN_F4_ID_EMCY_STEPPER;
            frame.dlc = 4U;
            frame.data[0] = c->emcy_slots[slot].fault_code;
            frame.data[1] = c->emcy_slots[slot].severity;
            frame.data[2] = (uint8_t)(c->emcy_slots[slot].aux_value & 0xFFU);
            frame.data[3] = (uint8_t)((c->emcy_slots[slot].aux_value >> 8) & 0xFFU);

            mb = port->submit_tx(port->ctx, &frame);
            if ((mb >= 0) && (mb < (int8_t)CAN_F4_TX_MAILBOXES))
            {
                c->emcy_in_flight = true;
                c->emcy_mailbox = (uint8_t)mb;
                c->emcy_inflight_slot = slot;
                free_cnt--;
            }
        }
    }

    /* 0x182 TPDO1：无在途且空邮箱 >= 2（为 0x082 至少预留 1 个邮箱）才入箱 */
    if (send_tpdo && (tpdo_data8 != NULL))
    {
        if ((!c->tpdo_in_flight) && (free_cnt >= 2U))
        {
            CanF4TxFrame_t frame;
            int8_t mb;

            memset(&frame, 0, sizeof(frame));
            frame.id = CAN_F4_ID_TPDO1_STEPPER;
            frame.dlc = 8U;
            memcpy(frame.data, tpdo_data8, 8U);

            mb = port->submit_tx(port->ctx, &frame);
            if ((mb >= 0) && (mb < (int8_t)CAN_F4_TX_MAILBOXES))
            {
                c->tpdo_in_flight = true;
                c->tpdo_mailbox = (uint8_t)mb;
            }
        }
        else
        {
            c->tpdo_throttled_cnt++;
        }
    }
}

void CanF4Core_OnBusOff(CanF4Core_t *c, uint32_t now_ms)
{
    if (c == NULL)
    {
        return;
    }
    can_f4_enter_bo_internal(c, now_ms);
}

CanF4PollResult_t CanF4Core_PollBusOff(CanF4Core_t *c, const CanF4Port_t *port,
                                       const CanF4HwStatus_t *hw_status,
                                       uint32_t now_ms)
{
    bool can_try_restart;

    if ((c == NULL) || (port == NULL) || (hw_status == NULL))
    {
        return CAN_F4_POLL_STEP_FAILED;
    }

    /* 在线态检测到新的 Bus-Off，立即切入 BO_ENTER */
    if (((c->bo_state == CAN_F4_BO_NONE) || (c->bo_state == CAN_F4_BO_RECOVERED)) &&
        hw_status->boff_active)
    {
        can_f4_enter_bo_internal(c, now_ms);
    }

    if (c->bo_state == CAN_F4_BO_NONE)
    {
        return CAN_F4_POLL_ONLINE;
    }
    if (c->bo_state == CAN_F4_BO_RECOVERED)
    {
        return CAN_F4_POLL_RECOVERED;
    }

    /* BO_ENTER：立即中止 3 个发件箱（ABRQ0/1/2）并进入 201 ms 退避 */
    if (c->bo_state == CAN_F4_BO_ENTER)
    {
        if (port->abort_all_tx != NULL)
        {
            port->abort_all_tx(port->ctx);
        }
        c->emcy_in_flight = false;
        c->tpdo_in_flight = false;
        c->bo_since_ms = now_ms;
        c->bo_state = CAN_F4_BO_BACKOFF;
        return CAN_F4_POLL_ENTERED_BO;
    }

    /* BO_BACKOFF：未满 201 ms 继续退避 */
    if ((uint32_t)(now_ms - c->bo_since_ms) < CAN_F4_BO_BACKOFF_MS)
    {
        return CAN_F4_POLL_BACKOFF_WAIT;
    }

    can_try_restart = (!c->reset_required) &&
                      ((hw_status->tme_mask & CAN_F4_TME_ALL_EMPTY) == CAN_F4_TME_ALL_EMPTY) &&
                      hw_status->is_listening;

    if (can_try_restart)
    {
        /* 路径 1：RESTART (Stop -> DrainHwRxFifos -> Start -> ActivateNotification) */
        if ((port->stop == NULL) || (!port->stop(port->ctx)) ||
            (!CanF4Core_DrainHwRxFifos(port)) ||
            (port->start == NULL) || (!port->start(port->ctx)) ||
            (port->activate_notify == NULL) || (!port->activate_notify(port->ctx)))
        {
            can_f4_backoff_retry_reset(c, now_ms);
            return CAN_F4_POLL_STEP_FAILED;
        }
        if ((port->is_bus_off != NULL) && port->is_bus_off(port->ctx))
        {
            c->reset_required = true;
            can_f4_enter_bo_internal(c, now_ms);
            return CAN_F4_POLL_REENTERED_BO;
        }
        can_f4_finish_recovery(c, port, false);
        return CAN_F4_POLL_RECOVERED;
    }

    /* 路径 2：RESET（前序 Stop/DeInit 失败由 RCC_CAN1 强复位接管，复位后每步必成功） */
    if (port->stop != NULL)
    {
        (void)port->stop(port->ctx);
    }
    if (port->deinit != NULL)
    {
        (void)port->deinit(port->ctx);
    }

    if ((port->rcc_force_reset == NULL) || (!port->rcc_force_reset(port->ctx)) ||
        (port->init == NULL) || (!port->init(port->ctx)) ||
        (port->config_filter == NULL) || (!port->config_filter(port->ctx)) ||
        (!CanF4Core_DrainHwRxFifos(port)) ||
        (port->start == NULL) || (!port->start(port->ctx)) ||
        (port->activate_notify == NULL) || (!port->activate_notify(port->ctx)))
    {
        can_f4_backoff_retry_reset(c, now_ms);
        return CAN_F4_POLL_STEP_FAILED;
    }

    if ((port->is_bus_off != NULL) && port->is_bus_off(port->ctx))
    {
        c->reset_required = true;
        can_f4_enter_bo_internal(c, now_ms);
        return CAN_F4_POLL_REENTERED_BO;
    }

    can_f4_finish_recovery(c, port, true);
    return CAN_F4_POLL_RECOVERED;
}
