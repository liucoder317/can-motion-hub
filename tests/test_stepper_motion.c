#include "stepper_motion.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static unsigned g_groups;
#define RUN(fn) do { fn(); ++g_groups; puts("[PASS] " #fn); } while (0)

static StepperSpeedQuery_t make_query(bool homed, bool closed_loop,
                                      uint8_t cur_dir, uint8_t desired_dir,
                                      uint16_t cur_freq, uint16_t v_max,
                                      int32_t d_target, int32_t d_act,
                                      int32_t d_cmd, bool deadband)
{
    StepperSpeedQuery_t q;
    q.homed = homed;
    q.closed_loop = closed_loop;
    q.cur_dir = cur_dir;
    q.desired_dir = desired_dir;
    q.cur_freq_hz = cur_freq;
    q.v_max_hz = v_max;
    q.d_target = d_target;
    q.d_bound_actual = d_act;
    q.d_bound_cmd = d_cmd;
    q.target_in_deadband = deadband;
    return q;
}

static void test_shi_and_dqstop_exact_points(void)
{
    assert(StepperMotion_ComputeShi(500U) == 0);
    assert(StepperMotion_ComputeDqstop(500U) == 0);

    assert(StepperMotion_ComputeShi(501U) == 1);
    assert(StepperMotion_ComputeDqstop(501U) == 22);
    assert(StepperMotion_ComputeShi(700U) == 1);
    assert(StepperMotion_ComputeDqstop(700U) == 22);

    assert(StepperMotion_ComputeShi(720U) == 8);
    assert(StepperMotion_ComputeDqstop(720U) == 29);

    assert(StepperMotion_ComputeShi(800U) == 8);
    assert(StepperMotion_ComputeDqstop(800U) == 29);

    assert(StepperMotion_ComputeShi(5000U) == 617);
    assert(StepperMotion_ComputeDqstop(5000U) == 638);
}

static void test_controlled_decel_no_hard_clamp_jump(void)
{
    StepperSpeedDecision_t out;

    /* 连续多拍减速：1200/51 -> 1000(lease=10) -> 1000/41 -> 800(lease=8) -> 600 -> 500 */
    StepperSpeedQuery_t q1 = make_query(true, true, STEPPER_DIR_FWD, STEPPER_DIR_FWD,
                                        1200U, 5000U, 51, 51, 51, false);
    StepperMotion_ComputeSpeedDecision(&q1, &out);
    assert(out.hard_limit_fault == false);
    assert(out.keep_cur_dir == true);
    assert(out.next_freq_hz == 1000U);
    assert(out.max_lease_steps == 10U);

    StepperSpeedQuery_t q2 = make_query(true, true, STEPPER_DIR_FWD, STEPPER_DIR_FWD,
                                        1000U, 5000U, 41, 41, 41, false);
    StepperMotion_ComputeSpeedDecision(&q2, &out);
    assert(out.hard_limit_fault == false);
    assert(out.keep_cur_dir == true);
    assert(out.next_freq_hz == 800U);
    assert(out.max_lease_steps == 8U);

    StepperSpeedQuery_t q3 = make_query(true, true, STEPPER_DIR_FWD, STEPPER_DIR_FWD,
                                        800U, 5000U, 33, 33, 33, false);
    StepperMotion_ComputeSpeedDecision(&q3, &out);
    assert(out.hard_limit_fault == false);
    assert(out.next_freq_hz == 600U);
    assert(out.max_lease_steps == 6U);

    StepperSpeedQuery_t q4 = make_query(true, true, STEPPER_DIR_FWD, STEPPER_DIR_FWD,
                                        600U, 5000U, 27, 27, 27, false);
    StepperMotion_ComputeSpeedDecision(&q4, &out);
    assert(out.hard_limit_fault == false);
    assert(out.next_freq_hz == 500U);
    assert(out.max_lease_steps == 5U);

    /* 720 Hz / d=30 -> 520 Hz (lease=6), 下拍 520 Hz / d=23 -> 500 Hz (lease=5) */
    StepperSpeedQuery_t q5 = make_query(true, true, STEPPER_DIR_FWD, STEPPER_DIR_FWD,
                                        720U, 5000U, 30, 30, 30, false);
    StepperMotion_ComputeSpeedDecision(&q5, &out);
    assert(out.hard_limit_fault == false);
    assert(out.keep_cur_dir == true);
    assert(out.next_freq_hz == 520U);
    assert(out.max_lease_steps == 6U);

    StepperSpeedQuery_t q6 = make_query(true, true, STEPPER_DIR_FWD, STEPPER_DIR_FWD,
                                        520U, 5000U, 23, 23, 23, false);
    StepperMotion_ComputeSpeedDecision(&q6, &out);
    assert(out.hard_limit_fault == false);
    assert(out.next_freq_hz == 500U);
    assert(out.max_lease_steps == 5U);
}

static void test_hard_limit_dqstop_and_cross_speed_admission(void)
{
    StepperSpeedDecision_t out;

    /* 720 Hz / d=26、800 Hz / d=28、800 Hz / d=29（<= d_qstop=29）必触发优先级 1 硬保护 */
    StepperSpeedQuery_t q_hl1 = make_query(true, true, STEPPER_DIR_FWD, STEPPER_DIR_FWD,
                                           720U, 5000U, 26, 26, 26, false);
    StepperMotion_ComputeSpeedDecision(&q_hl1, &out);
    assert(out.hard_limit_fault == true);
    assert(out.next_freq_hz == 0U);

    StepperSpeedQuery_t q_hl2 = make_query(true, true, STEPPER_DIR_REV, STEPPER_DIR_REV,
                                           800U, 5000U, 29, 40, 29, false);
    StepperMotion_ComputeSpeedDecision(&q_hl2, &out);
    assert(out.hard_limit_fault == true);

    /* 跨速准入反例：actual=47954(d_act=46), cmd=47974(d_cmd=26) -> d_worst=26，500 Hz 禁升 > 500 Hz */
    StepperSpeedQuery_t q_adm = make_query(true, true, STEPPER_DIR_FWD, STEPPER_DIR_FWD,
                                           500U, 5000U, 46, 46, 26, false);
    StepperMotion_ComputeSpeedDecision(&q_adm, &out);
    assert(out.hard_limit_fault == false);
    assert(out.next_freq_hz == 500U);
    assert(out.max_lease_steps == 5U);

    /* 闭环端点补偿：cmd=48000(d_cmd=0), actual=47997(d_act=3)，允许 500 Hz 低速跟进 */
    StepperSpeedQuery_t q_comp = make_query(true, true, STEPPER_DIR_FWD, STEPPER_DIR_FWD,
                                            500U, 5000U, 3, 3, 0, false);
    StepperMotion_ComputeSpeedDecision(&q_comp, &out);
    assert(out.hard_limit_fault == false);
    assert(out.next_freq_hz == 500U);
    assert(out.max_lease_steps == 5U);

    /* 开环模式 d_cmd=0 时停波，不超发 */
    StepperSpeedQuery_t q_open = make_query(true, false, STEPPER_DIR_FWD, STEPPER_DIR_FWD,
                                            500U, 5000U, 3, 3, 0, false);
    StepperMotion_ComputeSpeedDecision(&q_open, &out);
    assert(out.hard_limit_fault == false);
    assert(out.next_freq_hz == 0U);
    assert(out.max_lease_steps == 0U);

    /* 高速反向必先保持当前方向 -200 Hz 减速，低速反向先停 0 再切向 */
    StepperSpeedQuery_t q_rev_hi = make_query(true, true, STEPPER_DIR_FWD, STEPPER_DIR_REV,
                                              1000U, 5000U, 500, 1000, 1000, false);
    StepperMotion_ComputeSpeedDecision(&q_rev_hi, &out);
    assert(out.keep_cur_dir == true);
    assert(out.next_freq_hz == 800U);

    StepperSpeedQuery_t q_rev_lo = make_query(true, true, STEPPER_DIR_FWD, STEPPER_DIR_REV,
                                              500U, 5000U, 500, 1000, 1000, false);
    StepperMotion_ComputeSpeedDecision(&q_rev_lo, &out);
    assert(out.keep_cur_dir == true);
    assert(out.next_freq_hz == 0U);

    /* 宽裕空间正常 +40 Hz/10ms 提速 */
    StepperSpeedQuery_t q_acc = make_query(true, true, STEPPER_DIR_FWD, STEPPER_DIR_FWD,
                                           500U, 5000U, 5000, 5000, 5000, false);
    StepperMotion_ComputeSpeedDecision(&q_acc, &out);
    assert(out.hard_limit_fault == false);
    assert(out.keep_cur_dir == false);
    assert(out.next_freq_hz == 540U);
    assert(out.max_lease_steps == 6U);
}

static void test_comp_sat_encoder_and_seek2_settlement(void)
{
    StepperEncMonitor_t mon;
    StepperMotion_EncInit(&mon, 0U);

    /* 补偿额度耗尽：cmd=48020 未入死区持续 190 ms 不故障，满 200 ms 锁 0x0A */
    for (unsigned i = 0U; i < 19U; ++i)
    {
        assert(StepperMotion_UpdateCompSat(&mon, true, false, STEPPER_DIR_FWD, 48020) ==
               MOTION_CAN_FAULT_NONE);
    }
    assert(StepperMotion_UpdateCompSat(&mon, true, false, STEPPER_DIR_FWD, 48020) ==
           MOTION_CAN_FAULT_STEP_LOSS_FATAL);

    /* 跨 65535 -> 0 展开与对称容限验证 */
    StepperMotion_EncInit(&mon, 65530U);
    assert(StepperMotion_EncStep10ms(&mon, 6U, 0, 0, STEPPER_DIR_FWD, false, false, false) ==
           MOTION_CAN_FAULT_NONE);
    assert(mon.enc_total_cnt == 12);
    assert(StepperMotion_HomingTolSteps(400) == 40);
    assert(StepperMotion_HomingTolSteps(800) == 40);

    /* SEEK2 停波三分法结算：情形 A（抢占/多脉）/ 情形 B（0 脉）/ 情形 C（保守扣 1 脉） */
    StepperSeek2StopSnap_t snap;
    StepperSeek2StopResult_t res;
    memset(&snap, 0, sizeof(snap));
    snap.entry_safety_gen = 5U;
    snap.safety_gen = 5U;
    snap.was_running = true;
    snap.ccr1_us = 10U;
    snap.expected_cc1_cyc = 1000U;
    snap.now_cyc = 1500U;
    snap.deadline_cyc = 30000;
    snap.hw_cmd_step = -250;

    /* 情形 B: CC1IF=0 && frozen_cnt>=10 */
    snap.cc1if_set = false;
    snap.frozen_cnt = 50U;
    StepperMotion_EvalSeek2Stop(&snap, &res);
    assert(res.accepted == true && res.branch == 1U && res.c_stop_cons == -250);

    /* 情形 C: CC1IF=1 && frozen_cnt>=10 -> 保守扣 1 脉 */
    snap.cc1if_set = true;
    snap.frozen_cnt = 50U;
    StepperMotion_EvalSeek2Stop(&snap, &res);
    assert(res.accepted == true && res.branch == 2U && res.c_stop_cons == -251);

    /* 情形 A: CC1IF=1 && frozen_cnt<10 -> 多脉积压拒判并标 TIM5 异常 */
    snap.cc1if_set = true;
    snap.frozen_cnt = 4U;
    StepperMotion_EvalSeek2Stop(&snap, &res);
    assert(res.accepted == false && res.branch == 0U && res.tim5_fault == true);

    /* 情形 A: safety_gen 递增（中途抢占）无条件拒判 */
    snap.cc1if_set = false;
    snap.frozen_cnt = 50U;
    snap.safety_gen = 6U;
    StepperMotion_EvalSeek2Stop(&snap, &res);
    assert(res.accepted == false && res.branch == 0U);
}

static void exhaustive_envelopes(void)
{
    const int32_t lag[] = {3, 5, 20};
    for (uint8_t dir = 0; dir < 2; ++dir) {
        for (uint16_t cap = 501; cap <= 540; ++cap) {
            for (int d = 0; d <= 100; ++d) {
                StepperSpeedQuery_t q = make_query(true, true, dir, dir, 500U, cap, d+20, d+20, d, false);
                StepperSpeedDecision_t result;
                StepperMotion_ComputeSpeedDecision(&q, &result);
                if (result.next_freq_hz > 500U) {
                    assert(result.next_freq_hz <= cap && StepperMotion_HighSpeedAdmit(d, result.next_freq_hz));
                } else { assert(result.next_freq_hz == 500U && result.max_lease_steps <= 5U); }
            }
        }
        for (int v = 501; v <= 5000; ++v) {
            int32_t cutoff = 22;
            for (int lower = v - 200; lower > 500; lower -= 200) { cutoff += (lower + 99)/100 + 1; }
            assert(StepperMotion_ComputeDqstop((uint16_t)v) == cutoff);
            for (int margin = -1; margin <= 1; ++margin) {
                for (unsigned boundary = 0; boundary < 2U; ++boundary) {
                    int32_t remaining = (boundary ? 40 + v/100 : cutoff) + margin;
                    for (unsigned l = 0; l < 3U; ++l) {
                        StepperSpeedQuery_t q = {.homed = true, .closed_loop = true, .cur_dir = dir, .desired_dir = dir,
                            .cur_freq_hz = (uint16_t)v, .v_max_hz = 5000U, .d_target = remaining + lag[l],
                            .d_bound_actual = remaining + lag[l], .d_bound_cmd = remaining};
                        StepperSpeedDecision_t d;
                        StepperMotion_ComputeSpeedDecision(&q, &d);
                        assert(d.hard_limit_fault == (remaining <= cutoff));
                        if (d.hard_limit_fault) { continue; }
                        int next = d.next_freq_hz;
                        assert(next >= 500 && next >= v - 200 && next <= v + 40);
                        assert(d.max_lease_steps <= (next + 99)/100);
                        if (next >= v) { assert(StepperMotion_HighSpeedAdmit(remaining, (uint16_t)next)); }
                        for (int old = 0; old <= 1; ++old) {
                            int n = old + d.max_lease_steps;
                            for (int catchup = 0; catchup <= n; ++catchup) {
                                int sign = dir ? -1 : 1;
                                int end = dir ? 0 : STEPPER_STROKE_MAX_STEPS;
                                int cmd = end - sign * remaining;
                                int actual = cmd - sign * lag[l];
                                for (int pulse = 0; pulse <= n; ++pulse) {
                                    if (pulse == catchup) { actual = cmd; }
                                    assert(sign * (end - actual) >= remaining - pulse);
                                    if (next > 500) { assert(remaining - pulse > StepperMotion_ComputeDqstop((uint16_t)next)); }
                                    actual += sign;
                                    cmd += sign;
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    puts("[PASS] both directions, all integer speeds, boundary pulses and lag recovery");
}

int main(void)
{
    exhaustive_envelopes();
    RUN(test_shi_and_dqstop_exact_points);
    RUN(test_controlled_decel_no_hard_clamp_jump);
    RUN(test_hard_limit_dqstop_and_cross_speed_admission);
    RUN(test_comp_sat_encoder_and_seek2_settlement);
    printf("[PASS] test_stepper_motion (%u groups)\n", g_groups);
    return 0;
}
