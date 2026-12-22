#include "bsp_safety_f4_core.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct
{
    unsigned force_stop_cnt;
    unsigned stop_pwm_cnt;
    unsigned apply_lease_cnt;
    uint16_t last_lease;
    uint16_t last_arr;
    uint8_t last_dir;
} MockPortCtx_t;

static BspSafetyGuard_t g_guard;
static BspStepperLeaseState_t g_hw;
static MockPortCtx_t g_mock;
static BspSafetyPort_t g_port;
static unsigned g_groups;

#define RUN(fn) do { fn(); ++g_groups; puts("[PASS] " #fn); } while (0)

static void mock_force_stop(void *ctx)
{
    MockPortCtx_t *m = (MockPortCtx_t *)ctx;
    m->force_stop_cnt += 1U;
}

static void mock_stop_pwm(void *ctx)
{
    MockPortCtx_t *m = (MockPortCtx_t *)ctx;
    m->stop_pwm_cnt += 1U;
}

static void mock_apply_lease(void *ctx, const BspStepperHw_Cmd_t *cmd, uint16_t lease_steps)
{
    MockPortCtx_t *m = (MockPortCtx_t *)ctx;
    m->apply_lease_cnt += 1U;
    m->last_lease = lease_steps;
    m->last_arr = cmd->arr;
    m->last_dir = cmd->dir_out;
}

static void reset_env(void)
{
    memset(&g_mock, 0, sizeof(g_mock));
    g_port.ctx = &g_mock;
    g_port.force_stop_hw = mock_force_stop;
    g_port.stop_pwm_keep_en = mock_stop_pwm;
    g_port.apply_lease_hw = mock_apply_lease;
    BspSafety_Init(&g_guard, &g_hw);
}

static BspStepperHw_Cmd_t make_cmd(bool en, uint8_t dir, uint16_t period_us,
                                   int32_t stop_step, uint16_t max_lease)
{
    BspStepperHw_Cmd_t cmd;
    cmd.en_out = en;
    cmd.dir_out = dir;
    cmd.arr = (uint16_t)(period_us - 1U);
    cmd.ccr1 = BSP_SAFETY_TIM5_CCR1_US;
    cmd.stop_cmd_step = stop_step;
    cmd.max_lease_steps = max_lease;
    return cmd;
}

static void test_init_defaults_locked(void)
{
    reset_env();
    assert(g_guard.safety_inhibit == true);
    assert(g_guard.safety_gen == 1U);
    assert(g_guard.estop_latch_pending == false);
    assert(g_guard.estop_level_active == false);
    assert(g_guard.rx_overflow_pending == false);
    assert(BspSafety_HasAnyTim5Fault(&g_guard) == false);
    assert(g_hw.cmd_step == 0);
    assert(g_hw.lease_steps == 0U);
    assert(g_hw.pwm_running == false);
    assert(g_hw.en_active == false);
}

static void test_release_inhibit_gates_and_preemption(void)
{
    reset_env();

    /* 空指针与 hw_clear_ok=false 必须拒绝 */
    assert(BspSafety_TryReleaseInhibit(NULL, 1U, true) == false);
    assert(BspSafety_TryReleaseInhibit(&g_guard, 1U, false) == false);
    assert(g_guard.safety_inhibit == true);

    /* 代次号不匹配（模拟主循环核验完状态后被 ISR 抢占递增 safety_gen）必须拒绝 */
    assert(BspSafety_TryReleaseInhibit(&g_guard, 2U, true) == false);
    assert(g_guard.safety_inhibit == true);

    /* 全部门槛满足才放行 */
    assert(BspSafety_TryReleaseInhibit(&g_guard, 1U, true) == true);
    assert(g_guard.safety_inhibit == false);

    /* ESTOP_LATCH 后，即便收到 SAFE_DISABLE 清了电平，粘性锁存仍在，仍必须拒绝解锁 */
    BspSafety_OnEvent(&g_guard, &g_hw, &g_port, BSP_SAFETY_EVT_ESTOP_LATCH, 1U);
    assert(g_guard.safety_inhibit == true);
    assert(g_guard.safety_gen == 2U);
    assert(g_guard.estop_latch_pending == true);
    assert(g_guard.estop_level_active == true);

    BspSafety_OnEvent(&g_guard, &g_hw, &g_port, BSP_SAFETY_EVT_SAFE_DISABLE, 0U);
    assert(g_guard.safety_gen == 3U);
    assert(g_guard.estop_level_active == false);
    assert(g_guard.estop_latch_pending == true);
    assert(BspSafety_TryReleaseInhibit(&g_guard, 3U, true) == false);
    assert(g_guard.safety_inhibit == true);

    /* 清掉粘性急停锁存且拿最新代次号才能解锁 */
    BspSafety_ClearPendingFlags(&g_guard, true, false, false);
    assert(BspSafety_TryReleaseInhibit(&g_guard, 2U, true) == false);
    assert(BspSafety_TryReleaseInhibit(&g_guard, 3U, true) == true);
    assert(g_guard.safety_inhibit == false);

    /* RX 溢出与 TIM5 异常未清时必须拒绝解锁 */
    BspSafety_OnEvent(&g_guard, &g_hw, &g_port, BSP_SAFETY_EVT_RX_OVERFLOW, 0U);
    assert(BspSafety_TryReleaseInhibit(&g_guard, g_guard.safety_gen, true) == false);
    BspSafety_ClearPendingFlags(&g_guard, false, true, false);
    assert(BspSafety_TryReleaseInhibit(&g_guard, g_guard.safety_gen, true) == true);

    BspSafety_OnEvent(&g_guard, &g_hw, &g_port, BSP_SAFETY_EVT_TIM5_OVERRUN, 0U);
    assert(BspSafety_TryReleaseInhibit(&g_guard, g_guard.safety_gen, true) == false);
    BspSafety_ClearPendingFlags(&g_guard, false, false, true);
    assert(BspSafety_TryReleaseInhibit(&g_guard, g_guard.safety_gen, true) == true);
}

static void test_commit_lease_guard_and_cap(void)
{
    reset_env();
    BspStepperHw_Cmd_t cmd = make_cmd(true, BSP_STEPPER_DIR_FWD, 200U, 1000, 77U);

    /* 空指针拒绝 */
    assert(BspSafety_CommitLease(NULL, &g_hw, &g_port, 1U, &cmd) == false);
    assert(BspSafety_CommitLease(&g_guard, NULL, &g_port, 1U, &cmd) == false);
    assert(BspSafety_CommitLease(&g_guard, &g_hw, &g_port, 1U, NULL) == false);

    /* 总闸未解锁时必须 force_stop 且拒绝发放租约 */
    assert(BspSafety_CommitLease(&g_guard, &g_hw, &g_port, 1U, &cmd) == false);
    assert(g_mock.force_stop_cnt == 1U);
    assert(g_mock.apply_lease_cnt == 0U);
    assert(g_hw.pwm_running == false);

    /* 解锁后若代次号过期，同样 force_stop 并拒绝 */
    assert(BspSafety_TryReleaseInhibit(&g_guard, 1U, true) == true);
    assert(BspSafety_CommitLease(&g_guard, &g_hw, &g_port, 99U, &cmd) == false);
    assert(g_mock.force_stop_cnt == 2U);
    assert(g_mock.apply_lease_cnt == 0U);

    /* en_out=false 时 force_stop 并返回 false */
    BspStepperHw_Cmd_t dis_cmd = make_cmd(false, BSP_STEPPER_DIR_FWD, 200U, 1000, 77U);
    assert(BspSafety_CommitLease(&g_guard, &g_hw, &g_port, 1U, &dis_cmd) == false);
    assert(g_mock.force_stop_cnt == 3U);

    /* 正向剩余 1000 步，必须截断在 max_lease_steps=77 */
    assert(BspSafety_CommitLease(&g_guard, &g_hw, &g_port, 1U, &cmd) == true);
    assert(g_mock.apply_lease_cnt == 1U);
    assert(g_mock.last_lease == 77U);
    assert(g_hw.lease_steps == 77U);
    assert(g_hw.active_period_us == 200U);
    assert(g_hw.pwm_running == true);
    assert(g_hw.en_active == true);
    assert(g_hw.active_dir == BSP_STEPPER_DIR_FWD);

    /* 正向剩余仅 5 步（< max_lease_steps=77），只能发 5 步 */
    g_hw.cmd_step = 995;
    assert(BspSafety_CommitLease(&g_guard, &g_hw, &g_port, 1U, &cmd) == true);
    assert(g_mock.last_lease == 5U);
    assert(g_hw.lease_steps == 5U);

    /* 正向已到达或越过 stop_cmd_step（rem <= 0），停 PWM 保使能 */
    g_hw.cmd_step = 1000;
    assert(BspSafety_CommitLease(&g_guard, &g_hw, &g_port, 1U, &cmd) == true);
    assert(g_mock.stop_pwm_cnt == 1U);
    assert(g_hw.pwm_running == false);
    assert(g_hw.en_active == true);

    /* 反向运动：cmd_step=1000 -> stop=200，剩余 800 步截断在 10 步 */
    BspStepperHw_Cmd_t rev_cmd = make_cmd(true, BSP_STEPPER_DIR_REV, 2000U, 200, 10U);
    assert(BspSafety_CommitLease(&g_guard, &g_hw, &g_port, 1U, &rev_cmd) == true);
    assert(g_mock.last_lease == 10U);
    assert(g_hw.active_dir == BSP_STEPPER_DIR_REV);
    assert(g_hw.active_period_us == 2000U);

    /* 反向仅剩 3 步 */
    g_hw.cmd_step = 203;
    assert(BspSafety_CommitLease(&g_guard, &g_hw, &g_port, 1U, &rev_cmd) == true);
    assert(g_mock.last_lease == 3U);

    /* 反向已到达（rem <= 0），停 PWM 保使能 */
    g_hw.cmd_step = 200;
    assert(BspSafety_CommitLease(&g_guard, &g_hw, &g_port, 1U, &rev_cmd) == true);
    assert(g_mock.stop_pwm_cnt == 2U);
    assert(g_hw.pwm_running == false);
    assert(g_hw.en_active == true);
}

static void test_tim5_cc1_cyccnt_wrap_and_stall(void)
{
    reset_env();
    assert(BspSafety_TryReleaseInhibit(&g_guard, 1U, true) == true);

    /* 5000 Hz (200 us)，32-bit CYCCNT 跨越 0xFFFFFFFF -> 0 回绕测试 */
    BspStepperHw_Cmd_t cmd = make_cmd(true, BSP_STEPPER_DIR_FWD, 200U, 2, 2U);
    assert(BspSafety_CommitLease(&g_guard, &g_hw, &g_port, 1U, &cmd) == true);
    g_hw.expected_cc1_cyc = 0xFFFFFF00U;

    /* 第 1 脉：跨回绕后仅延迟 10 us（1680 cycles < 30240 cycles），正常入账 */
    uint32_t pulse1_cyc = g_hw.expected_cc1_cyc + (10U * BSP_SAFETY_CYC_PER_US);
    assert(BspSafety_OnTim5Cc1Isr(&g_guard, &g_hw, &g_port, pulse1_cyc, 20U) == true);
    assert(g_hw.cmd_step == 1);
    assert(g_hw.lease_steps == 1U);
    assert(g_hw.pwm_running == true);

    /* 第 2 脉（末脉）：正常结清，frozen_cnt >= 10，置 normal_lease_exhausted */
    uint32_t pulse2_cyc = g_hw.expected_cc1_cyc + (5U * BSP_SAFETY_CYC_PER_US);
    assert(BspSafety_OnTim5Cc1Isr(&g_guard, &g_hw, &g_port, pulse2_cyc, 15U) == true);
    assert(g_hw.cmd_step == 2);
    assert(g_hw.lease_steps == 0U);
    assert(g_hw.pwm_running == false);
    assert(g_hw.normal_lease_exhausted == true);

    /* 跨回绕首脉迟到 215 us（>= 180 us 截止）必须触发 TIM5_OVERRUN 锁存 */
    BspStepperHw_Cmd_t cmd2 = make_cmd(true, BSP_STEPPER_DIR_FWD, 200U, 100, 10U);
    assert(BspSafety_CommitLease(&g_guard, &g_hw, &g_port, g_guard.safety_gen, &cmd2) == true);
    g_hw.expected_cc1_cyc = 0xFFFFF000U;
    uint32_t late_cyc = g_hw.expected_cc1_cyc + (215U * BSP_SAFETY_CYC_PER_US);
    assert(BspSafety_OnTim5Cc1Isr(&g_guard, &g_hw, &g_port, late_cyc, 20U) == false);
    assert(g_guard.tim5_overrun_latched == true);
    assert(g_guard.safety_inhibit == true);

    /* 恢复并验证 1 ms 轮询 15 ms 单停摆保护 */
    BspSafety_ClearPendingFlags(&g_guard, false, false, true);
    assert(BspSafety_TryReleaseInhibit(&g_guard, g_guard.safety_gen, true) == true);
    assert(BspSafety_CommitLease(&g_guard, &g_hw, &g_port, g_guard.safety_gen, &cmd2) == true);
    for (unsigned ms = 0U; ms < 14U; ++ms)
    {
        assert(BspSafety_On1msStallCheck(&g_guard, &g_hw, &g_port, false) == true);
    }
    assert(BspSafety_On1msStallCheck(&g_guard, &g_hw, &g_port, false) == false);
    assert(g_guard.tim5_stall_latched == true);
    assert(g_guard.safety_inhibit == true);
}

int main(void)
{
    RUN(test_init_defaults_locked);
    RUN(test_release_inhibit_gates_and_preemption);
    RUN(test_commit_lease_guard_and_cap);
    RUN(test_tim5_cc1_cyccnt_wrap_and_stall);
    printf("[PASS] test_bsp_safety_f4 (%u groups)\n", g_groups);
    return 0;
}
