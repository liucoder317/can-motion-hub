#include "bsp_can_f4_core.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct
{
    CanF4TxSnapshot_t snap;
    uint8_t last_cleared_rqcp;
    uint32_t clear_rqcp_calls;
    int8_t next_mailbox;
    uint32_t submit_calls;
    CanF4TxFrame_t last_frame;
    uint32_t abort_calls;

    uint8_t rx_pending;
    uint8_t rx_pop_calls;
    uint8_t rx_fail_on_call; /* 1-based，0 表示不注入读失败 */

    bool fail_stop;
    bool fail_deinit;
    bool fail_rcc_reset;
    bool fail_init;
    bool fail_config_filter;
    bool fail_start;
    bool fail_activate_notify;
    bool boff_after_recover;

    uint32_t stop_calls;
    uint32_t deinit_calls;
    uint32_t rcc_reset_calls;
    uint32_t init_calls;
    uint32_t filter_calls;
    uint32_t start_calls;
    uint32_t notify_calls;
    uint32_t flush_soft_rx_calls;
} FakeCanF4_t;

static CanF4TxSnapshot_t fake_sample_tx(void *ctx)
{
    FakeCanF4_t *f = (FakeCanF4_t *)ctx;
    return f->snap;
}

static void fake_clear_rqcp(void *ctx, uint8_t rqcp_mask)
{
    FakeCanF4_t *f = (FakeCanF4_t *)ctx;
    f->last_cleared_rqcp = rqcp_mask;
    f->clear_rqcp_calls++;
    f->snap.rqcp_mask &= (uint8_t)(~rqcp_mask);
    f->snap.txok_mask &= (uint8_t)(~rqcp_mask);
}

static int8_t fake_submit_tx(void *ctx, const CanF4TxFrame_t *frame)
{
    FakeCanF4_t *f = (FakeCanF4_t *)ctx;
    int8_t mb = f->next_mailbox;

    f->submit_calls++;
    f->last_frame = *frame;
    if ((mb >= 0) && (mb < (int8_t)CAN_F4_TX_MAILBOXES))
    {
        f->snap.tme_mask &= (uint8_t)(~(1U << (uint8_t)mb));
    }
    return mb;
}

static void fake_abort_all(void *ctx)
{
    FakeCanF4_t *f = (FakeCanF4_t *)ctx;
    f->abort_calls++;
    f->snap.tme_mask = CAN_F4_TME_ALL_EMPTY;
}

static uint8_t fake_rx_pending(void *ctx)
{
    FakeCanF4_t *f = (FakeCanF4_t *)ctx;
    return f->rx_pending;
}

static bool fake_rx_pop_discard(void *ctx)
{
    FakeCanF4_t *f = (FakeCanF4_t *)ctx;
    f->rx_pop_calls++;
    if ((f->rx_fail_on_call != 0U) && (f->rx_pop_calls == f->rx_fail_on_call))
    {
        return false;
    }
    if (f->rx_pending > 0U)
    {
        f->rx_pending--;
    }
    return true;
}

static bool fake_stop(void *ctx)
{
    FakeCanF4_t *f = (FakeCanF4_t *)ctx;
    f->stop_calls++;
    return !f->fail_stop;
}

static bool fake_deinit(void *ctx)
{
    FakeCanF4_t *f = (FakeCanF4_t *)ctx;
    f->deinit_calls++;
    return !f->fail_deinit;
}

static bool fake_rcc_reset(void *ctx)
{
    FakeCanF4_t *f = (FakeCanF4_t *)ctx;
    f->rcc_reset_calls++;
    return !f->fail_rcc_reset;
}

static bool fake_init(void *ctx)
{
    FakeCanF4_t *f = (FakeCanF4_t *)ctx;
    f->init_calls++;
    return !f->fail_init;
}

static bool fake_config_filter(void *ctx)
{
    FakeCanF4_t *f = (FakeCanF4_t *)ctx;
    f->filter_calls++;
    return !f->fail_config_filter;
}

static bool fake_start(void *ctx)
{
    FakeCanF4_t *f = (FakeCanF4_t *)ctx;
    f->start_calls++;
    return !f->fail_start;
}

static bool fake_activate_notify(void *ctx)
{
    FakeCanF4_t *f = (FakeCanF4_t *)ctx;
    f->notify_calls++;
    return !f->fail_activate_notify;
}

static bool fake_is_bus_off(void *ctx)
{
    FakeCanF4_t *f = (FakeCanF4_t *)ctx;
    return f->boff_after_recover;
}

static void fake_flush_soft_rx(void *ctx)
{
    FakeCanF4_t *f = (FakeCanF4_t *)ctx;
    f->flush_soft_rx_calls++;
}

static CanF4Port_t make_port(FakeCanF4_t *f)
{
    CanF4Port_t port;

    memset(&port, 0, sizeof(port));
    port.ctx = f;
    port.sample_tx = fake_sample_tx;
    port.clear_rqcp = fake_clear_rqcp;
    port.submit_tx = fake_submit_tx;
    port.abort_all_tx = fake_abort_all;
    port.hw_rx_pending = fake_rx_pending;
    port.hw_rx_pop_discard = fake_rx_pop_discard;
    port.stop = fake_stop;
    port.deinit = fake_deinit;
    port.rcc_force_reset = fake_rcc_reset;
    port.init = fake_init;
    port.config_filter = fake_config_filter;
    port.start = fake_start;
    port.activate_notify = fake_activate_notify;
    port.is_bus_off = fake_is_bus_off;
    port.flush_soft_rx = fake_flush_soft_rx;
    return port;
}

static void init_fake(FakeCanF4_t *f)
{
    memset(f, 0, sizeof(*f));
    f->snap.tme_mask = CAN_F4_TME_ALL_EMPTY;
    f->next_mailbox = 0;
}

/* 组 1：邮箱预留（0x182 须 >=2 空箱）与 TXOK 单一确认清除 pending_emcy */
static void test_mailbox_reservation_and_txok_single_source(void)
{
    CanF4Core_t core;
    FakeCanF4_t fake;
    CanF4Port_t port;
    const uint8_t tpdo[8] = {1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U};

    CanF4Core_Init(&core);
    init_fake(&fake);
    port = make_port(&fake);

    /* 1. 仅剩 1 个空邮箱时，0x182 必须被节流让位给 0x082 */
    fake.snap.tme_mask = 0x01U;
    CanF4Core_ServiceTx(&core, &port, tpdo, true);
    assert(fake.submit_calls == 0U);
    assert(core.tpdo_in_flight == false);
    assert(core.tpdo_throttled_cnt == 1U);

    /* 2. 有 2 个空邮箱时，0x182 可入箱且同拍仅 1 帧在途 */
    fake.snap.tme_mask = 0x03U;
    fake.next_mailbox = 1;
    CanF4Core_ServiceTx(&core, &port, tpdo, true);
    assert(fake.submit_calls == 1U);
    assert(fake.last_frame.id == CAN_F4_ID_TPDO1_STEPPER);
    assert(core.tpdo_in_flight == true);
    assert(core.tpdo_mailbox == 1U);

    /* 0x182 在途时不可再发第二帧 0x182 */
    fake.snap.tme_mask = CAN_F4_TME_ALL_EMPTY;
    CanF4Core_ServiceTx(&core, &port, tpdo, true);
    assert(fake.submit_calls == 1U);
    assert(core.tpdo_throttled_cnt == 2U);

    /* 0x182 收到 RQCP=1 && TXOK=1 后清 tpdo_in_flight 并写 1 清 RQCP */
    fake.snap.rqcp_mask = (1U << 1);
    fake.snap.txok_mask = (1U << 1);
    CanF4Core_ServiceTx(&core, &port, NULL, false);
    assert(core.tpdo_in_flight == false);
    assert(core.tpdo_tx_ok_cnt == 1U);
    assert(fake.last_cleared_rqcp == (1U << 1));

    /* 3. 排队 2 个不同 EMCY，仅剩 1 个空箱也允许发 0x082，但同拍最多 1 帧在途 */
    assert(CanF4Core_QueueEmcy(&core, 0x0AU, 2U, 0x1234U));
    assert(CanF4Core_QueueEmcy(&core, 0x0DU, 2U, 0x5678U));
    assert(CanF4Core_HasPendingEmcy(&core) == true);

    fake.snap.tme_mask = 0x01U; /* 仅 1 空箱，验证 0x082 专用预留 */
    fake.next_mailbox = 0;
    CanF4Core_ServiceTx(&core, &port, tpdo, true);
    assert(fake.submit_calls == 2U);
    assert(fake.last_frame.id == CAN_F4_ID_EMCY_STEPPER);
    assert(fake.last_frame.dlc == 4U);
    assert(fake.last_frame.data[0] == 0x0AU);
    assert(fake.last_frame.data[2] == 0x34U);
    assert(fake.last_frame.data[3] == 0x12U);
    assert(core.emcy_in_flight == true);
    assert(core.emcy_mailbox == 0U);
    assert(CanF4Core_HasPendingEmcy(&core) == true);

    /* 4. 反例：RQCP=1 但 TXOK=0（总线干扰发送失败），必须清 in_flight 但绝不清 pending_emcy */
    fake.snap.rqcp_mask = (1U << 0);
    fake.snap.txok_mask = 0U;
    fake.snap.tme_mask = 0x00U; /* 先不给空箱，单独检查结算状态 */
    CanF4Core_ServiceTx(&core, &port, NULL, false);
    assert(core.emcy_in_flight == false);
    assert(core.emcy_tx_fail_cnt == 1U);
    assert(core.emcy_tx_ok_cnt == 0U);
    assert(CanF4Core_HasPendingEmcy(&core) == true);
    assert((core.pending_emcy_mask & (uint16_t)(1U << CanF4Core_EmcySlotFromFault(0x0AU))) != 0U);

    /* 5. 重试第一帧 0x0A -> RQCP=1 && TXOK=1 后仅清 0x0A 槽位，0x0D 仍待发 */
    fake.snap.tme_mask = CAN_F4_TME_ALL_EMPTY;
    fake.next_mailbox = 2;
    CanF4Core_ServiceTx(&core, &port, NULL, false);
    assert(fake.submit_calls == 3U);
    assert(fake.last_frame.data[0] == 0x0AU);
    assert(core.emcy_in_flight == true);
    assert(core.emcy_mailbox == 2U);

    fake.snap.rqcp_mask = (1U << 2);
    fake.snap.txok_mask = (1U << 2);
    fake.snap.tme_mask = 0x00U;
    CanF4Core_ServiceTx(&core, &port, NULL, false);
    assert(core.emcy_in_flight == false);
    assert(core.emcy_tx_ok_cnt == 1U);
    assert((core.pending_emcy_mask & (uint16_t)(1U << CanF4Core_EmcySlotFromFault(0x0AU))) == 0U);
    assert(CanF4Core_HasPendingEmcy(&core) == true); /* 0x0D 尚未确认，仍拦截 FAULT_RESET */

    /* 6. 第二帧 0x0D 发送并 TXOK=1 确认后，HasPendingEmcy 才归零 */
    fake.snap.tme_mask = CAN_F4_TME_ALL_EMPTY;
    fake.next_mailbox = 1;
    CanF4Core_ServiceTx(&core, &port, NULL, false);
    assert(fake.submit_calls == 4U);
    assert(fake.last_frame.data[0] == 0x0DU);

    fake.snap.rqcp_mask = (1U << 1);
    fake.snap.txok_mask = (1U << 1);
    fake.snap.tme_mask = CAN_F4_TME_ALL_EMPTY;
    CanF4Core_ServiceTx(&core, &port, NULL, false);
    assert(core.emcy_tx_ok_cnt == 2U);
    assert(CanF4Core_HasPendingEmcy(&core) == false);
}

/* 组 2：有界硬件 RX FIFO 排空（0/3/8 成功，9 超限拒恢复，读失败拒恢复） */
static void test_bounded_rx_fifo_drain(void)
{
    FakeCanF4_t fake;
    CanF4Port_t port;

    /* 1. 空指针拒恢复 */
    assert(CanF4Core_DrainHwRxFifos(NULL) == false);
    init_fake(&fake);
    port = make_port(&fake);
    port.hw_rx_pending = NULL;
    assert(CanF4Core_DrainHwRxFifos(&port) == false);

    /* 2. 0 帧：立即成功且不读 */
    init_fake(&fake);
    port = make_port(&fake);
    fake.rx_pending = 0U;
    assert(CanF4Core_DrainHwRxFifos(&port) == true);
    assert(fake.rx_pop_calls == 0U);

    /* 3. 3 帧：读 3 次后清空成功 */
    init_fake(&fake);
    port = make_port(&fake);
    fake.rx_pending = 3U;
    assert(CanF4Core_DrainHwRxFifos(&port) == true);
    assert(fake.rx_pop_calls == 3U);
    assert(fake.rx_pending == 0U);

    /* 4. 恰好 8 帧：边界允许，读 8 次后清空成功 */
    init_fake(&fake);
    port = make_port(&fake);
    fake.rx_pending = CAN_F4_RX_DRAIN_MAX;
    assert(CanF4Core_DrainHwRxFifos(&port) == true);
    assert(fake.rx_pop_calls == CAN_F4_RX_DRAIN_MAX);
    assert(fake.rx_pending == 0U);

    /* 5. 反例：9 帧（超 8 次上限仍非空）必须停在 8 次并返回 false */
    init_fake(&fake);
    port = make_port(&fake);
    fake.rx_pending = CAN_F4_RX_DRAIN_MAX + 1U;
    assert(CanF4Core_DrainHwRxFifos(&port) == false);
    assert(fake.rx_pop_calls == CAN_F4_RX_DRAIN_MAX);
    assert(fake.rx_pending == 1U);

    /* 6. 反例：第 3 次读硬件报错，必须立即中止并返回 false */
    init_fake(&fake);
    port = make_port(&fake);
    fake.rx_pending = 5U;
    fake.rx_fail_on_call = 3U;
    assert(CanF4Core_DrainHwRxFifos(&port) == false);
    assert(fake.rx_pop_calls == 3U);
}

/* 组 3：Bus-Off RESTART 路径正常恢复及各步失败退回 RESET */
static void test_bus_off_restart_path_and_step_failures(void)
{
    CanF4Core_t core;
    FakeCanF4_t fake;
    CanF4Port_t port;
    CanF4HwStatus_t hw;
    const uint8_t tpdo[8] = {0};
    int step_case;

    /* 1. 正常 RESTART 路径（退避 200 ms 仍等待，201 ms 恢复） */
    CanF4Core_Init(&core);
    init_fake(&fake);
    port = make_port(&fake);
    assert(CanF4Core_QueueEmcy(&core, 0x0EU, 2U, 0U));

    CanF4Core_OnBusOff(&core, 1000U);
    assert(CanF4Core_IsOffline(&core) == true);
    assert(core.bo_state == CAN_F4_BO_ENTER);

    /* 离线态严禁发 0x082 或 0x182，且 pending_emcy 必须保留 */
    CanF4Core_ServiceTx(&core, &port, tpdo, true);
    assert(fake.submit_calls == 0U);
    assert(CanF4Core_HasPendingEmcy(&core) == true);

    hw.boff_active = true;
    hw.tme_mask = CAN_F4_TME_ALL_EMPTY;
    hw.is_listening = true;
    assert(CanF4Core_PollBusOff(&core, &port, &hw, 1000U) == CAN_F4_POLL_ENTERED_BO);
    assert(fake.abort_calls == 1U);
    assert(core.bo_state == CAN_F4_BO_BACKOFF);

    assert(CanF4Core_PollBusOff(&core, &port, &hw, 1200U) == CAN_F4_POLL_BACKOFF_WAIT);
    assert(core.bo_state == CAN_F4_BO_BACKOFF);

    fake.rx_pending = 4U;
    assert(CanF4Core_PollBusOff(&core, &port, &hw, 1201U) == CAN_F4_POLL_RECOVERED);
    assert(core.bo_state == CAN_F4_BO_RECOVERED);
    assert(CanF4Core_IsBusOffRecovered(&core) == true);
    assert(CanF4Core_IsOffline(&core) == false);
    assert(core.bo_restart_ok_cnt == 1U);
    assert(core.rx_order_gate == 1U);
    assert(fake.flush_soft_rx_calls == 1U);
    assert(fake.rx_pending == 0U);
    assert(CanF4Core_HasPendingEmcy(&core) == true);

    /* 2. 遍历 RESTART 每一步失败（stop / drain读错 / drain超限 / start / activate_notify） */
    for (step_case = 0; step_case < 5; ++step_case)
    {
        CanF4Core_Init(&core);
        init_fake(&fake);
        port = make_port(&fake);
        hw.boff_active = true;
        hw.tme_mask = CAN_F4_TME_ALL_EMPTY;
        hw.is_listening = true;

        assert(CanF4Core_PollBusOff(&core, &port, &hw, 500U) == CAN_F4_POLL_ENTERED_BO);

        if (step_case == 0)
        {
            fake.fail_stop = true;
        }
        else if (step_case == 1)
        {
            fake.rx_pending = 3U;
            fake.rx_fail_on_call = 2U;
        }
        else if (step_case == 2)
        {
            fake.rx_pending = CAN_F4_RX_DRAIN_MAX + 2U;
        }
        else if (step_case == 3)
        {
            fake.fail_start = true;
        }
        else
        {
            fake.fail_activate_notify = true;
        }

        assert(CanF4Core_PollBusOff(&core, &port, &hw, 701U) == CAN_F4_POLL_STEP_FAILED);
        assert(core.bo_state == CAN_F4_BO_BACKOFF);
        assert(core.reset_required == true);
        assert(core.rx_order_gate == 0U);
        assert(fake.flush_soft_rx_calls == 0U);

        /* 失败后重置退避起点为 701 ms：901 ms 仍等待，902 ms 自动切 RESET 路径恢复 */
        fake.fail_stop = false;
        fake.fail_start = false;
        fake.fail_activate_notify = false;
        fake.rx_pending = 2U;
        fake.rx_fail_on_call = 0U;
        fake.rx_pop_calls = 0U;

        assert(CanF4Core_PollBusOff(&core, &port, &hw, 901U) == CAN_F4_POLL_BACKOFF_WAIT);
        assert(CanF4Core_PollBusOff(&core, &port, &hw, 902U) == CAN_F4_POLL_RECOVERED);
        assert(core.bo_reset_ok_cnt == 1U);
        assert(fake.rcc_reset_calls == 1U);
        assert(core.reset_required == false);
        assert(core.rx_order_gate == 1U);
    }
}

/* 组 4：RESET 路径接管前序错误、复位后各步失败拒恢复、恢复中及恢复后重复 Bus-Off */
static void test_bus_off_reset_path_failures_and_repeated_boff(void)
{
    CanF4Core_t core;
    FakeCanF4_t fake;
    CanF4Port_t port;
    CanF4HwStatus_t hw;
    int step_case;

    /* 1. TME != 0x07 强制走 RESET，且前序 Stop/DeInit 报错必须由 RCC 复位接管成功 */
    CanF4Core_Init(&core);
    init_fake(&fake);
    port = make_port(&fake);
    fake.fail_stop = true;
    fake.fail_deinit = true;
    fake.rx_pending = 5U;

    hw.boff_active = true;
    hw.tme_mask = 0x03U; /* 未全空 -> 走 RESET */
    hw.is_listening = true;

    assert(CanF4Core_PollBusOff(&core, &port, &hw, 100U) == CAN_F4_POLL_ENTERED_BO);
    assert(CanF4Core_PollBusOff(&core, &port, &hw, 301U) == CAN_F4_POLL_RECOVERED);
    assert(fake.rcc_reset_calls == 1U);
    assert(fake.init_calls == 1U);
    assert(fake.filter_calls == 1U);
    assert(core.bo_reset_ok_cnt == 1U);
    assert(core.rx_order_gate == 1U);

    /* 2. 遍历 RESET 复位后全部强制步骤失败（rcc/init/filter/drain读错/drain超限/start/notify） */
    for (step_case = 0; step_case < 7; ++step_case)
    {
        CanF4Core_Init(&core);
        init_fake(&fake);
        port = make_port(&fake);
        hw.boff_active = true;
        hw.tme_mask = CAN_F4_TME_ALL_EMPTY;
        hw.is_listening = false; /* 非 LISTENING -> 走 RESET */

        assert(CanF4Core_PollBusOff(&core, &port, &hw, 200U) == CAN_F4_POLL_ENTERED_BO);

        if (step_case == 0)
        {
            fake.fail_rcc_reset = true;
        }
        else if (step_case == 1)
        {
            fake.fail_init = true;
        }
        else if (step_case == 2)
        {
            fake.fail_config_filter = true;
        }
        else if (step_case == 3)
        {
            fake.rx_pending = 4U;
            fake.rx_fail_on_call = 1U;
        }
        else if (step_case == 4)
        {
            fake.rx_pending = CAN_F4_RX_DRAIN_MAX + 1U;
        }
        else if (step_case == 5)
        {
            fake.fail_start = true;
        }
        else
        {
            fake.fail_activate_notify = true;
        }

        assert(CanF4Core_PollBusOff(&core, &port, &hw, 401U) == CAN_F4_POLL_STEP_FAILED);
        assert(core.bo_state == CAN_F4_BO_BACKOFF);
        assert(core.reset_required == true);
        assert(core.rx_order_gate == 0U);
    }

    /* 3. 恢复期间再次触发 BOFF -> 退回 BO_ENTER 并置 reset_required=true */
    CanF4Core_Init(&core);
    init_fake(&fake);
    port = make_port(&fake);
    hw.boff_active = true;
    hw.tme_mask = CAN_F4_TME_ALL_EMPTY;
    hw.is_listening = true;
    fake.boff_after_recover = true;

    assert(CanF4Core_PollBusOff(&core, &port, &hw, 1000U) == CAN_F4_POLL_ENTERED_BO);
    assert(core.bus_off_cnt == 1U);
    assert(CanF4Core_PollBusOff(&core, &port, &hw, 1201U) == CAN_F4_POLL_REENTERED_BO);
    assert(core.bo_state == CAN_F4_BO_ENTER);
    assert(core.bus_off_cnt == 2U);
    assert(core.reset_required == true);

    /* 清除总线短路后重新完成 201 ms 退避并通过 RESET 恢复 */
    fake.boff_after_recover = false;
    assert(CanF4Core_PollBusOff(&core, &port, &hw, 1201U) == CAN_F4_POLL_ENTERED_BO);
    assert(CanF4Core_PollBusOff(&core, &port, &hw, 1402U) == CAN_F4_POLL_RECOVERED);
    assert(core.bo_reset_ok_cnt == 1U);
    assert(core.rx_order_gate == 1U);

    /* 4. 已恢复后再次 Bus-Off（重复 Bus-Off）-> 再次进入 BO_ENTER 并在二次恢复后递增顺序戳 */
    hw.boff_active = true;
    assert(CanF4Core_PollBusOff(&core, &port, &hw, 2000U) == CAN_F4_POLL_ENTERED_BO);
    assert(core.bus_off_cnt == 3U);
    assert(CanF4Core_IsOffline(&core) == true);
    assert(CanF4Core_PollBusOff(&core, &port, &hw, 2201U) == CAN_F4_POLL_RECOVERED);
    assert(core.rx_order_gate == 2U);

    /* 5. FAULT_RESET 核销后 AckRecovered 归位至 BO_NONE */
    assert(CanF4Core_AckRecovered(&core) == true);
    assert(core.bo_state == CAN_F4_BO_NONE);
    assert(CanF4Core_AckRecovered(&core) == false);
}

int main(void)
{
    test_mailbox_reservation_and_txok_single_source();
    test_bounded_rx_fifo_drain();
    test_bus_off_restart_path_and_step_failures();
    test_bus_off_reset_path_failures_and_repeated_boff();
    printf("[PASS] test_bsp_can_f4_logic (4 groups)\n");
    return 0;
}
