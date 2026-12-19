#include "motion_can_proto.h"
#include <assert.h>
#include <stdio.h>

static unsigned test_count;
#define ASSERT_TRUE(expr) assert(expr)
#define ASSERT_FLOAT_NEAR(a, b, tol) assert(fabsf((a) - (b)) <= (tol))
#define RUN_TEST(fn) do { fn(); ++test_count; } while (0)

#include <math.h>
#include <stdint.h>
#include <string.h>

static void test_fault_table_and_severity(void)
{
    ASSERT_TRUE(MotionCan_IsValidFaultCode((uint8_t)MOTION_CAN_FAULT_NONE));
    ASSERT_TRUE(MotionCan_GetFaultSeverity(MOTION_CAN_FAULT_NONE) == MOTION_CAN_SEV_NONE);

    ASSERT_TRUE(MotionCan_IsValidFaultCode((uint8_t)MOTION_CAN_FAULT_STEP_LOSS_WARN));
    ASSERT_TRUE(MotionCan_GetFaultSeverity(MOTION_CAN_FAULT_STEP_LOSS_WARN) == MOTION_CAN_SEV_WARN);

    const MotionCan_FaultCode_t fatal_codes[] = {
        MOTION_CAN_FAULT_OCP_HW,
        MOTION_CAN_FAULT_OCP_SW,
        MOTION_CAN_FAULT_VBUS_OVP,
        MOTION_CAN_FAULT_VBUS_UVP,
        MOTION_CAN_FAULT_ADC_STALL,
        MOTION_CAN_FAULT_CALIB_INIT,
        MOTION_CAN_FAULT_ENCODER_ERR,
        MOTION_CAN_FAULT_HARD_LIMIT,
        MOTION_CAN_FAULT_STEP_LOSS_FATAL,
        MOTION_CAN_FAULT_HOMING_TIMEOUT,
        MOTION_CAN_FAULT_CAN_WDG_TIMEOUT,
        MOTION_CAN_FAULT_ESTOP_BROADCAST,
        MOTION_CAN_FAULT_CAN_BUS_OFF,
        MOTION_CAN_FAULT_OVERSPEED,
        MOTION_CAN_FAULT_INTERNAL
    };

    for (size_t i = 0U; i < (sizeof(fatal_codes) / sizeof(fatal_codes[0])); ++i)
    {
        ASSERT_TRUE(MotionCan_IsValidFaultCode((uint8_t)fatal_codes[i]));
        ASSERT_TRUE(MotionCan_GetFaultSeverity(fatal_codes[i]) == MOTION_CAN_SEV_FATAL_LATCH);
    }

    ASSERT_TRUE(MOTION_CAN_FAULT_OVERSPEED == 0x0FU);
    ASSERT_TRUE(!MotionCan_IsValidFaultCode(0x10U));
    ASSERT_TRUE(!MotionCan_IsValidFaultCode(0x80U));
    ASSERT_TRUE(MotionCan_GetFaultSeverity((MotionCan_FaultCode_t)0x55U) == MOTION_CAN_SEV_FATAL_LATCH);
}

static void test_position_wire_format_and_guards(void)
{
    ASSERT_TRUE(MOTION_CAN_ID_RPDO2_POS_FOC == 0x401U);
    const uint8_t expected[8] = {0xFFU, 0x10U, 0xC0U, 0xBDU, 0xF0U, 0xFFU, 0xD0U, 0x51U};
    MotionCan_PosCmdFrame_t cmd = {.seq = 255U, .target_pos_mrad = -1000000, .max_vel_crad_s = 20944U};
    MotionCan_PosCmdFrame_t out = {0};
    uint8_t buf[8] = {0};
    uint8_t dlc = 0U;
    ASSERT_TRUE(MotionCan_EncodePosCmd(&cmd, buf, &dlc) == MOTION_CAN_OK);
    ASSERT_TRUE((dlc == 8U) && (memcmp(buf, expected, 8U) == 0));
    ASSERT_TRUE(MotionCan_DecodePosCmd(buf, dlc, &out) == MOTION_CAN_OK);
    ASSERT_TRUE((out.seq == 255U) && (out.target_pos_mrad == -1000000) && (out.max_vel_crad_s == 20944U));
    ASSERT_TRUE(MotionCan_EncodePosCmd(NULL, buf, &dlc) == MOTION_CAN_ERR_NULL_PTR);
    ASSERT_TRUE(MotionCan_DecodePosCmd(buf, dlc, NULL) == MOTION_CAN_ERR_NULL_PTR);
    for (uint8_t n = 0U; n <= 9U; n++)
    {
        if (n != 8U)
        {
            ASSERT_TRUE(MotionCan_DecodePosCmd(buf, n, &out) == MOTION_CAN_ERR_INVALID_DLC);
        }
    }
    buf[0] = 0U;
    for (uint32_t flags = 0U; flags < 256U; flags++)
    {
        if (flags != 0x10U)
        {
            buf[1] = (uint8_t)flags;
            ASSERT_TRUE(MotionCan_DecodePosCmd(buf, 8U, &out) == MOTION_CAN_ERR_OUT_OF_RANGE);
            ASSERT_TRUE(out.seq == 255U);
        }
    }
    buf[1] = 0x10U;
    buf[2]--; /* -1000001 mrad */
    ASSERT_TRUE(MotionCan_DecodePosCmd(buf, 8U, &out) == MOTION_CAN_ERR_OUT_OF_RANGE);
    cmd.target_pos_mrad = -1000001;
    ASSERT_TRUE(MotionCan_EncodePosCmd(&cmd, buf, &dlc) == MOTION_CAN_ERR_OUT_OF_RANGE);
    cmd.target_pos_mrad = 1000001;
    ASSERT_TRUE(MotionCan_EncodePosCmd(&cmd, buf, &dlc) == MOTION_CAN_ERR_OUT_OF_RANGE);
    cmd.target_pos_mrad = 1000000;
    cmd.seq = 0U;
    cmd.max_vel_crad_s = 0U;
    ASSERT_TRUE(MotionCan_EncodePosCmd(&cmd, buf, &dlc) == MOTION_CAN_OK);
    ASSERT_TRUE(MotionCan_DecodePosCmd(buf, dlc, &out) == MOTION_CAN_OK);
    ASSERT_TRUE((out.target_pos_mrad == 1000000) && (out.seq == 0U) && (out.max_vel_crad_s == 0U));
    buf[2]++;
    ASSERT_TRUE(MotionCan_DecodePosCmd(buf, dlc, &out) == MOTION_CAN_ERR_OUT_OF_RANGE);
    buf[2]--;
    for (uint32_t speed = 0U; speed <= UINT16_MAX; speed++)
    {
        const bool valid = (speed == 0U) || ((speed >= 10U) && (speed <= 20944U));
        const MotionCan_Status_t status = valid ? MOTION_CAN_OK : MOTION_CAN_ERR_OUT_OF_RANGE;
        cmd.max_vel_crad_s = (uint16_t)speed;
        buf[6] = (uint8_t)speed;
        buf[7] = (uint8_t)(speed >> 8U);
        ASSERT_TRUE(MotionCan_DecodePosCmd(buf, dlc, &out) == status);
        ASSERT_TRUE(MotionCan_EncodePosCmd(&cmd, buf, &dlc) == status);
    }
}

static void test_feedback_saturation_before_narrowing(void)
{
    ASSERT_TRUE(MotionCan_SaturateI16(32768.0f) == INT16_MAX);
    ASSERT_TRUE(MotionCan_SaturateI16(-32769.0f) == INT16_MIN);
    ASSERT_TRUE(MotionCan_SaturateI16((float)INT64_MAX) == INT16_MAX);
    ASSERT_TRUE(MotionCan_SaturateI16((float)INT64_MIN) == INT16_MIN);
    ASSERT_TRUE(MotionCan_SaturateI16(-1.6f) == -2);
    ASSERT_TRUE(MotionCan_SaturateI16(1.6f) == 2);
    ASSERT_TRUE(MotionCan_SaturateI16(NAN) == 0);
    ASSERT_TRUE(MotionCan_SaturateI16(INFINITY) == INT16_MAX);
}

static void test_mit_bounds_and_bit_layout(void)
{
    uint8_t buf[8] = {0};
    uint8_t dlc = 0U;
    MotionCan_MitCmdFrame_t decoded;
    memset(&decoded, 0, sizeof(decoded));

    /* 全下界应打包为全 0x00 且解码无误差 */
    const MotionCan_MitCmdFrame_t min_cmd = {
        .p_des_rad = MOTION_CAN_MIT_P_MIN_RAD,
        .v_des_rad_s = MOTION_CAN_MIT_V_MIN_RAD_S,
        .kp = MOTION_CAN_MIT_KP_MIN,
        .kd = MOTION_CAN_MIT_KD_MIN,
        .iq_ff_a = MOTION_CAN_MIT_IQ_MIN_A
    };
    ASSERT_TRUE(MotionCan_EncodeMitCmd(&min_cmd, buf, &dlc) == MOTION_CAN_OK);
    ASSERT_TRUE(dlc == 8U);
    for (size_t i = 0U; i < 8U; ++i)
    {
        ASSERT_TRUE(buf[i] == 0x00U);
    }
    ASSERT_TRUE(MotionCan_DecodeMitCmd(buf, dlc, &decoded) == MOTION_CAN_OK);
    ASSERT_FLOAT_NEAR(decoded.p_des_rad, -12.5f, 1e-6f);
    ASSERT_FLOAT_NEAR(decoded.v_des_rad_s, -45.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(decoded.kp, 0.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(decoded.kd, 0.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(decoded.iq_ff_a, -3.0f, 1e-6f);

    /* 全上界应打包为全 0xFF 且解码无误差 */
    const MotionCan_MitCmdFrame_t max_cmd = {
        .p_des_rad = MOTION_CAN_MIT_P_MAX_RAD,
        .v_des_rad_s = MOTION_CAN_MIT_V_MAX_RAD_S,
        .kp = MOTION_CAN_MIT_KP_MAX,
        .kd = MOTION_CAN_MIT_KD_MAX,
        .iq_ff_a = MOTION_CAN_MIT_IQ_MAX_A
    };
    ASSERT_TRUE(MotionCan_EncodeMitCmd(&max_cmd, buf, &dlc) == MOTION_CAN_OK);
    ASSERT_TRUE(dlc == 8U);
    for (size_t i = 0U; i < 8U; ++i)
    {
        ASSERT_TRUE(buf[i] == 0xFFU);
    }
    ASSERT_TRUE(MotionCan_DecodeMitCmd(buf, dlc, &decoded) == MOTION_CAN_OK);
    ASSERT_FLOAT_NEAR(decoded.p_des_rad, 12.5f, 1e-6f);
    ASSERT_FLOAT_NEAR(decoded.v_des_rad_s, 45.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(decoded.kp, 10.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(decoded.kd, 2.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(decoded.iq_ff_a, 3.0f, 1e-6f);

    /* 非对称已知位模式，严格校验 B0..B7 大端位拼接 */
    const uint8_t known_raw[8] = {
        0x12U, 0x34U, /* p = 0x1234 */
        0xABU, 0xC5U, /* v = 0xABC, kp[11:8] = 0x5 */
        0x67U,        /* kp = 0x567 */
        0x89U, 0xADU, /* kd = 0x89A, iq[11:8] = 0xD */
        0xEFU         /* iq = 0xDEF */
    };
    ASSERT_TRUE(MotionCan_DecodeMitCmd(known_raw, 8U, &decoded) == MOTION_CAN_OK);
    ASSERT_FLOAT_NEAR(decoded.p_des_rad, ((float)0x1234U / 65535.0f) * 25.0f - 12.5f, 1e-5f);
    ASSERT_FLOAT_NEAR(decoded.v_des_rad_s, ((float)0xABCU / 4095.0f) * 90.0f - 45.0f, 1e-4f);
    ASSERT_FLOAT_NEAR(decoded.kp, ((float)0x567U / 4095.0f) * 10.0f, 1e-5f);
    ASSERT_FLOAT_NEAR(decoded.kd, ((float)0x89AU / 4095.0f) * 2.0f, 1e-5f);
    ASSERT_FLOAT_NEAR(decoded.iq_ff_a, ((float)0xDEFU / 4095.0f) * 6.0f - 3.0f, 1e-5f);

    /* 再编码回原始字节应逐字节完全一致 */
    ASSERT_TRUE(MotionCan_EncodeMitCmd(&decoded, buf, &dlc) == MOTION_CAN_OK);
    ASSERT_TRUE(memcmp(buf, known_raw, 8U) == 0);
}

static void test_mit_quantization_precision_and_out_of_range(void)
{
    uint8_t buf[8] = {0};
    uint8_t dlc = 0U;
    MotionCan_MitCmdFrame_t decoded;
    memset(&decoded, 0, sizeof(decoded));

    /* 典型运行指令与零点往返量化误差应严格 <= 0.5 LSB */
    const MotionCan_MitCmdFrame_t nominal = {
        .p_des_rad = 3.1415926f,
        .v_des_rad_s = -12.345f,
        .kp = 4.25f,
        .kd = 0.35f,
        .iq_ff_a = 0.0f
    };
    ASSERT_TRUE(MotionCan_EncodeMitCmd(&nominal, buf, &dlc) == MOTION_CAN_OK);
    ASSERT_TRUE(MotionCan_DecodeMitCmd(buf, dlc, &decoded) == MOTION_CAN_OK);
    ASSERT_FLOAT_NEAR(decoded.p_des_rad, nominal.p_des_rad, 0.00020f);
    ASSERT_FLOAT_NEAR(decoded.v_des_rad_s, nominal.v_des_rad_s, 0.0115f);
    ASSERT_FLOAT_NEAR(decoded.kp, nominal.kp, 0.0013f);
    ASSERT_FLOAT_NEAR(decoded.kd, nominal.kd, 0.00025f);
    ASSERT_FLOAT_NEAR(decoded.iq_ff_a, nominal.iq_ff_a, 0.00075f);

    /* 越界与 NaN/Inf 防护 */
    MotionCan_MitCmdFrame_t bad = nominal;
    bad.p_des_rad = 12.501f;
    ASSERT_TRUE(MotionCan_EncodeMitCmd(&bad, buf, &dlc) == MOTION_CAN_ERR_OUT_OF_RANGE);

    bad = nominal;
    bad.v_des_rad_s = -45.1f;
    ASSERT_TRUE(MotionCan_EncodeMitCmd(&bad, buf, &dlc) == MOTION_CAN_ERR_OUT_OF_RANGE);

    bad = nominal;
    bad.kp = -0.001f;
    ASSERT_TRUE(MotionCan_EncodeMitCmd(&bad, buf, &dlc) == MOTION_CAN_ERR_OUT_OF_RANGE);

    bad = nominal;
    bad.kd = 2.01f;
    ASSERT_TRUE(MotionCan_EncodeMitCmd(&bad, buf, &dlc) == MOTION_CAN_ERR_OUT_OF_RANGE);

    bad = nominal;
    bad.iq_ff_a = 3.01f;
    ASSERT_TRUE(MotionCan_EncodeMitCmd(&bad, buf, &dlc) == MOTION_CAN_ERR_OUT_OF_RANGE);

    bad = nominal;
    bad.p_des_rad = NAN;
    ASSERT_TRUE(MotionCan_EncodeMitCmd(&bad, buf, &dlc) == MOTION_CAN_ERR_OUT_OF_RANGE);

    bad = nominal;
    bad.iq_ff_a = INFINITY;
    ASSERT_TRUE(MotionCan_EncodeMitCmd(&bad, buf, &dlc) == MOTION_CAN_ERR_OUT_OF_RANGE);

    bad = nominal;
    bad.v_des_rad_s = -INFINITY;
    ASSERT_TRUE(MotionCan_EncodeMitCmd(&bad, buf, &dlc) == MOTION_CAN_ERR_OUT_OF_RANGE);
}

static void test_estop_emcy_and_heartbeat_codec(void)
{
    uint8_t buf[8] = {0};
    uint8_t dlc = 0U;

    /* 0x000 Estop */
    const MotionCan_EstopFrame_t estop_in = {
        .cmd = MOTION_CAN_ESTOP_LATCH,
        .src_node = MOTION_CAN_NODE_STEPPER_F405
    };
    MotionCan_EstopFrame_t estop_out;
    ASSERT_TRUE(MotionCan_EncodeEstop(&estop_in, buf, &dlc) == MOTION_CAN_OK);
    ASSERT_TRUE((dlc == 2U) && (buf[0] == 1U) && (buf[1] == 2U));
    ASSERT_TRUE(MotionCan_DecodeEstop(buf, dlc, &estop_out) == MOTION_CAN_OK);
    ASSERT_TRUE((estop_out.cmd == MOTION_CAN_ESTOP_LATCH) && (estop_out.src_node == 2U));

    /* 0x081 / 0x082 EMCY（小端 aux_value） */
    const MotionCan_EmcyFrame_t emcy_in = {
        .fault_code = MOTION_CAN_FAULT_VBUS_OVP,
        .severity = MOTION_CAN_SEV_FATAL_LATCH,
        .aux_value = 0x80E8U /* 33000 mV -> LE: E8 80 */
    };
    MotionCan_EmcyFrame_t emcy_out;
    ASSERT_TRUE(MotionCan_EncodeEmcy(&emcy_in, buf, &dlc) == MOTION_CAN_OK);
    ASSERT_TRUE((dlc == 4U) && (buf[0] == 0x03U) && (buf[1] == 0x02U) &&
                (buf[2] == 0xE8U) && (buf[3] == 0x80U));
    ASSERT_TRUE(MotionCan_DecodeEmcy(buf, dlc, &emcy_out) == MOTION_CAN_OK);
    ASSERT_TRUE((emcy_out.fault_code == MOTION_CAN_FAULT_VBUS_OVP) &&
                (emcy_out.severity == MOTION_CAN_SEV_FATAL_LATCH) &&
                (emcy_out.aux_value == 0x80E8U));

    /* 告警级 EMCY */
    const MotionCan_EmcyFrame_t warn_in = {
        .fault_code = MOTION_CAN_FAULT_STEP_LOSS_WARN,
        .severity = MOTION_CAN_SEV_WARN,
        .aux_value = 25U
    };
    ASSERT_TRUE(MotionCan_EncodeEmcy(&warn_in, buf, &dlc) == MOTION_CAN_OK);
    ASSERT_TRUE(MotionCan_DecodeEmcy(buf, dlc, &emcy_out) == MOTION_CAN_OK);
    ASSERT_TRUE((emcy_out.severity == MOTION_CAN_SEV_WARN) && (emcy_out.aux_value == 25U));

    /* 0x700 Heartbeat */
    const MotionCan_HeartbeatFrame_t hb_in = {
        .master_state = MOTION_CAN_STATE_OP_ENABLED,
        .seq = 0xA5U
    };
    MotionCan_HeartbeatFrame_t hb_out;
    ASSERT_TRUE(MotionCan_EncodeHeartbeat(&hb_in, buf, &dlc) == MOTION_CAN_OK);
    ASSERT_TRUE((dlc == 2U) && (buf[0] == 3U) && (buf[1] == 0xA5U));
    ASSERT_TRUE(MotionCan_DecodeHeartbeat(buf, dlc, &hb_out) == MOTION_CAN_OK);
    ASSERT_TRUE((hb_out.master_state == MOTION_CAN_STATE_OP_ENABLED) && (hb_out.seq == 0xA5U));
}

static void test_8byte_little_endian_frames_codec(void)
{
    uint8_t buf[8] = {0};
    uint8_t dlc = 0U;

    /* 0x181 FOC TPDO1（含负数 int16 小端补码） */
    const MotionCan_FocFeedbackFrame_t foc_in = {
        .seq = 13U,
        .state = MOTION_CAN_STATE_OP_ENABLED,
        .fault_code = MOTION_CAN_FAULT_NONE,
        .pos_mrad = (int16_t)-12345, /* 0xCFC7 -> LE: C7 CF */
        .vel_crad_s = (int16_t)32767, /* 0x7FFF -> LE: FF 7F */
        .iq_ma = (int16_t)-1500      /* 0xFA24 -> LE: 24 FA */
    };
    MotionCan_FocFeedbackFrame_t foc_out;
    ASSERT_TRUE(MotionCan_EncodeFocFeedback(&foc_in, buf, &dlc) == MOTION_CAN_OK);
    ASSERT_TRUE(dlc == 8U);
    ASSERT_TRUE((buf[0] == 0xD3U) && (buf[1] == 0x00U));
    ASSERT_TRUE((buf[2] == 0xC7U) && (buf[3] == 0xCFU));
    ASSERT_TRUE((buf[4] == 0xFFU) && (buf[5] == 0x7FU));
    ASSERT_TRUE((buf[6] == 0x24U) && (buf[7] == 0xFAU));
    ASSERT_TRUE(MotionCan_DecodeFocFeedback(buf, dlc, &foc_out) == MOTION_CAN_OK);
    ASSERT_TRUE((foc_out.seq == 13U) && (foc_out.state == MOTION_CAN_STATE_OP_ENABLED) &&
                (foc_out.fault_code == MOTION_CAN_FAULT_NONE) &&
                (foc_out.pos_mrad == -12345) && (foc_out.vel_crad_s == 32767) &&
                (foc_out.iq_ma == -1500));

    /* 0x202 Stepper RPDO1 */
    const MotionCan_StepperCmdFrame_t step_cmd_in = {
        .seq = 7U,
        .mode = MOTION_CAN_STEPPER_MODE_ABS,
        .flags = MOTION_CAN_STEPPER_FLAG_ENABLE_REQ,
        .target_pos_001mm = 18000U, /* 0x4650 -> LE: 50 46 */
        .max_freq_hz = 4000U        /* 0x0FA0 -> LE: A0 0F */
    };
    MotionCan_StepperCmdFrame_t step_cmd_out;
    ASSERT_TRUE(MotionCan_EncodeStepperCmd(&step_cmd_in, buf, &dlc) == MOTION_CAN_OK);
    ASSERT_TRUE(dlc == 8U);
    ASSERT_TRUE((buf[0] == 0x71U) && (buf[1] == 0x01U));
    ASSERT_TRUE((buf[2] == 0x50U) && (buf[3] == 0x46U));
    ASSERT_TRUE((buf[4] == 0xA0U) && (buf[5] == 0x0FU));
    ASSERT_TRUE((buf[6] == 0x00U) && (buf[7] == 0x00U));
    ASSERT_TRUE(MotionCan_DecodeStepperCmd(buf, dlc, &step_cmd_out) == MOTION_CAN_OK);
    ASSERT_TRUE((step_cmd_out.seq == 7U) && (step_cmd_out.mode == MOTION_CAN_STEPPER_MODE_ABS) &&
                (step_cmd_out.flags == MOTION_CAN_STEPPER_FLAG_ENABLE_REQ) &&
                (step_cmd_out.target_pos_001mm == 18000U) && (step_cmd_out.max_freq_hz == 4000U));

    /* HOLD 模式允许 max_freq_hz == 0 */
    const MotionCan_StepperCmdFrame_t hold_cmd = {
        .seq = 0U,
        .mode = MOTION_CAN_STEPPER_MODE_HOLD,
        .flags = 0U,
        .target_pos_001mm = 0U,
        .max_freq_hz = 0U
    };
    ASSERT_TRUE(MotionCan_EncodeStepperCmd(&hold_cmd, buf, &dlc) == MOTION_CAN_OK);
    ASSERT_TRUE(MotionCan_DecodeStepperCmd(buf, dlc, &step_cmd_out) == MOTION_CAN_OK);
    ASSERT_TRUE((step_cmd_out.mode == MOTION_CAN_STEPPER_MODE_HOLD) && (step_cmd_out.max_freq_hz == 0U));

    /* 0x182 Stepper TPDO1 */
    const MotionCan_StepperFeedbackFrame_t step_fb_in = {
        .seq = 15U,
        .state = MOTION_CAN_STATE_FAULT_LATCHED,
        .fault_code = MOTION_CAN_FAULT_STEP_LOSS_FATAL,
        .actual_pos_001mm = 12345U, /* 0x3039 -> LE: 39 30 */
        .step_err = (int16_t)-205,  /* 0xFF33 -> LE: 33 FF */
        .io_flags = (uint8_t)(MOTION_CAN_STEPPER_IO_HOMED | MOTION_CAN_STEPPER_IO_STEP_WARN)
    };
    MotionCan_StepperFeedbackFrame_t step_fb_out;
    ASSERT_TRUE(MotionCan_EncodeStepperFeedback(&step_fb_in, buf, &dlc) == MOTION_CAN_OK);
    ASSERT_TRUE(dlc == 8U);
    ASSERT_TRUE((buf[0] == 0xF5U) && (buf[1] == 0x0AU));
    ASSERT_TRUE((buf[2] == 0x39U) && (buf[3] == 0x30U));
    ASSERT_TRUE((buf[4] == 0x33U) && (buf[5] == 0xFFU));
    ASSERT_TRUE((buf[6] == 0x0CU) && (buf[7] == 0x00U));
    ASSERT_TRUE(MotionCan_DecodeStepperFeedback(buf, dlc, &step_fb_out) == MOTION_CAN_OK);
    ASSERT_TRUE((step_fb_out.seq == 15U) &&
                (step_fb_out.state == MOTION_CAN_STATE_FAULT_LATCHED) &&
                (step_fb_out.fault_code == MOTION_CAN_FAULT_STEP_LOSS_FATAL) &&
                (step_fb_out.actual_pos_001mm == 12345U) &&
                (step_fb_out.step_err == -205) &&
                (step_fb_out.io_flags == 0x0CU));

    /* 0x301 / 0x302 Ctrl（32-bit 小端 param） */
    const MotionCan_CtrlFrame_t ctrl_in = {
        .ctrl_cmd = MOTION_CAN_CTRL_SET_MODE,
        .sub_mode = 3U,
        .param = 0x12345678UL /* LE: 78 56 34 12 */
    };
    MotionCan_CtrlFrame_t ctrl_out;
    ASSERT_TRUE(MotionCan_EncodeCtrl(&ctrl_in, buf, &dlc) == MOTION_CAN_OK);
    ASSERT_TRUE(dlc == 8U);
    ASSERT_TRUE((buf[0] == 6U) && (buf[1] == 3U) &&
                (buf[2] == 0x78U) && (buf[3] == 0x56U) &&
                (buf[4] == 0x34U) && (buf[5] == 0x12U) &&
                (buf[6] == 0x00U) && (buf[7] == 0x00U));
    ASSERT_TRUE(MotionCan_DecodeCtrl(buf, dlc, &ctrl_out) == MOTION_CAN_OK);
    ASSERT_TRUE((ctrl_out.ctrl_cmd == MOTION_CAN_CTRL_SET_MODE) &&
                (ctrl_out.sub_mode == 3U) &&
                (ctrl_out.param == 0x12345678UL));
}

static void test_invalid_dlc_null_and_enum_guards(void)
{
    uint8_t buf[8] = {0};
    uint8_t dlc = 0U;

    MotionCan_EstopFrame_t estop;
    MotionCan_EmcyFrame_t emcy;
    MotionCan_MitCmdFrame_t mit;
    MotionCan_FocFeedbackFrame_t foc_fb;
    MotionCan_StepperCmdFrame_t step_cmd;
    MotionCan_StepperFeedbackFrame_t step_fb;
    MotionCan_CtrlFrame_t ctrl = {0};
    MotionCan_HeartbeatFrame_t hb = {0};

    /* 空指针防护 */
    ASSERT_TRUE(MotionCan_EncodeEstop(NULL, buf, &dlc) == MOTION_CAN_ERR_NULL_PTR);
    ASSERT_TRUE(MotionCan_DecodeEstop(NULL, 2U, &estop) == MOTION_CAN_ERR_NULL_PTR);
    ASSERT_TRUE(MotionCan_EncodeMitCmd(NULL, buf, &dlc) == MOTION_CAN_ERR_NULL_PTR);
    ASSERT_TRUE(MotionCan_DecodeMitCmd(buf, 8U, NULL) == MOTION_CAN_ERR_NULL_PTR);
    ASSERT_TRUE(MotionCan_EncodeCtrl(&ctrl, NULL, &dlc) == MOTION_CAN_ERR_NULL_PTR);
    ASSERT_TRUE(MotionCan_EncodeHeartbeat(&hb, buf, NULL) == MOTION_CAN_ERR_NULL_PTR);

    /* 非法 DLC 防护 */
    ASSERT_TRUE(MotionCan_DecodeEstop(buf, 1U, &estop) == MOTION_CAN_ERR_INVALID_DLC);
    ASSERT_TRUE(MotionCan_DecodeEstop(buf, 8U, &estop) == MOTION_CAN_ERR_INVALID_DLC);
    ASSERT_TRUE(MotionCan_DecodeEmcy(buf, 3U, &emcy) == MOTION_CAN_ERR_INVALID_DLC);
    ASSERT_TRUE(MotionCan_DecodeEmcy(buf, 8U, &emcy) == MOTION_CAN_ERR_INVALID_DLC);
    ASSERT_TRUE(MotionCan_DecodeMitCmd(buf, 7U, &mit) == MOTION_CAN_ERR_INVALID_DLC);
    ASSERT_TRUE(MotionCan_DecodeFocFeedback(buf, 6U, &foc_fb) == MOTION_CAN_ERR_INVALID_DLC);
    ASSERT_TRUE(MotionCan_DecodeStepperCmd(buf, 4U, &step_cmd) == MOTION_CAN_ERR_INVALID_DLC);
    ASSERT_TRUE(MotionCan_DecodeStepperFeedback(buf, 5U, &step_fb) == MOTION_CAN_ERR_INVALID_DLC);
    ASSERT_TRUE(MotionCan_DecodeCtrl(buf, 2U, &ctrl) == MOTION_CAN_ERR_INVALID_DLC);
    ASSERT_TRUE(MotionCan_DecodeHeartbeat(buf, 3U, &hb) == MOTION_CAN_ERR_INVALID_DLC);

    /* 枚举与数值越界防护 */
    buf[0] = 3U;
    buf[1] = 0U;
    ASSERT_TRUE(MotionCan_DecodeEstop(buf, 2U, &estop) == MOTION_CAN_ERR_OUT_OF_RANGE);

    /* EMCY 不允许 NONE 或 severity 不匹配 */
    emcy.fault_code = MOTION_CAN_FAULT_NONE;
    emcy.severity = MOTION_CAN_SEV_NONE;
    emcy.aux_value = 0U;
    ASSERT_TRUE(MotionCan_EncodeEmcy(&emcy, buf, &dlc) == MOTION_CAN_ERR_OUT_OF_RANGE);

    emcy.fault_code = MOTION_CAN_FAULT_OCP_HW;
    emcy.severity = MOTION_CAN_SEV_WARN; /* 致命故障错填为 WARN，应拦截 */
    ASSERT_TRUE(MotionCan_EncodeEmcy(&emcy, buf, &dlc) == MOTION_CAN_ERR_OUT_OF_RANGE);

    buf[0] = (uint8_t)MOTION_CAN_FAULT_OCP_HW;
    buf[1] = (uint8_t)MOTION_CAN_SEV_WARN;
    ASSERT_TRUE(MotionCan_DecodeEmcy(buf, 4U, &emcy) == MOTION_CAN_ERR_OUT_OF_RANGE);

    /* 步进频率越界、非法模式、保留标志位非零 */
    step_cmd.seq = 16U; /* 超过 4-bit 上限 15 */
    step_cmd.mode = MOTION_CAN_STEPPER_MODE_ABS;
    step_cmd.flags = 0U;
    step_cmd.target_pos_001mm = 1000U;
    step_cmd.max_freq_hz = 1000U;
    ASSERT_TRUE(MotionCan_EncodeStepperCmd(&step_cmd, buf, &dlc) == MOTION_CAN_ERR_OUT_OF_RANGE);

    step_cmd.seq = 1U;
    step_cmd.max_freq_hz = 499U;
    ASSERT_TRUE(MotionCan_EncodeStepperCmd(&step_cmd, buf, &dlc) == MOTION_CAN_ERR_OUT_OF_RANGE);

    step_cmd.max_freq_hz = 5001U;
    ASSERT_TRUE(MotionCan_EncodeStepperCmd(&step_cmd, buf, &dlc) == MOTION_CAN_ERR_OUT_OF_RANGE);

    step_cmd.max_freq_hz = 2000U;
    step_cmd.flags = 0x04U; /* 保留 bit2 置位 */
    ASSERT_TRUE(MotionCan_EncodeStepperCmd(&step_cmd, buf, &dlc) == MOTION_CAN_ERR_OUT_OF_RANGE);

    /* 反馈非法状态码与非法 io_flags */
    buf[0] = 0x06U; /* state=6 非法 */
    buf[1] = 0x00U;
    ASSERT_TRUE(MotionCan_DecodeFocFeedback(buf, 8U, &foc_fb) == MOTION_CAN_ERR_OUT_OF_RANGE);

    buf[0] = 0x01U;
    buf[1] = 0x00U;
    buf[6] = 0x20U; /* io_flags bit5 非法 */
    ASSERT_TRUE(MotionCan_DecodeStepperFeedback(buf, 8U, &step_fb) == MOTION_CAN_ERR_OUT_OF_RANGE);

    /* Ctrl 非法命令 */
    buf[0] = 0U;
    ASSERT_TRUE(MotionCan_DecodeCtrl(buf, 8U, &ctrl) == MOTION_CAN_ERR_OUT_OF_RANGE);
    buf[0] = 7U;
    ASSERT_TRUE(MotionCan_DecodeCtrl(buf, 8U, &ctrl) == MOTION_CAN_ERR_OUT_OF_RANGE);

    /* Heartbeat 非法状态 */
    buf[0] = 6U;
    buf[1] = 0U;
    ASSERT_TRUE(MotionCan_DecodeHeartbeat(buf, 2U, &hb) == MOTION_CAN_ERR_OUT_OF_RANGE);
}

static void test_cia402_legal_and_illegal_transitions(void)
{
    MotionCan_StateMachine_t sm;
    MotionCan_SmInit(&sm);

    /* 初始态必须为 INIT 且封波、不允许 RPDO */
    ASSERT_TRUE(sm.state == MOTION_CAN_STATE_INIT);
    ASSERT_TRUE(MotionCan_SmIsSafeDisabled(&sm));
    ASSERT_TRUE(!MotionCan_SmAllowsRpdoControl(&sm));

    /* INIT 下禁止直接使能、回零、封波、设模式、复位 */
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_ENABLE, 0U) ==
                MOTION_CAN_ERR_INVALID_TRANSITION);
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_HOMING, 0U) ==
                MOTION_CAN_ERR_INVALID_TRANSITION);
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_SET_MODE, 2U) ==
                MOTION_CAN_ERR_INVALID_TRANSITION);
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_FAULT_RESET, 0U) ==
                MOTION_CAN_ERR_INVALID_TRANSITION);

    /* INIT -> IDLE */
    ASSERT_TRUE(MotionCan_SmOnInitComplete(&sm) == MOTION_CAN_OK);
    ASSERT_TRUE(sm.state == MOTION_CAN_STATE_IDLE);
    ASSERT_TRUE(MotionCan_SmIsSafeDisabled(&sm));
    ASSERT_TRUE(!MotionCan_SmAllowsRpdoControl(&sm));

    /* 重复 InitComplete 应被拒绝 */
    ASSERT_TRUE(MotionCan_SmOnInitComplete(&sm) == MOTION_CAN_ERR_INVALID_TRANSITION);

    /* IDLE 下可设子模式，再进 HOMING -> 完成后回 IDLE */
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_SET_MODE, 4U) == MOTION_CAN_OK);
    ASSERT_TRUE(sm.sub_mode == 4U);
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_HOMING, 0U) == MOTION_CAN_OK);
    ASSERT_TRUE(sm.state == MOTION_CAN_STATE_HOMING);
    ASSERT_TRUE(!MotionCan_SmAllowsRpdoControl(&sm));
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_ENABLE, 0U) ==
                MOTION_CAN_ERR_INVALID_TRANSITION);
    ASSERT_TRUE(MotionCan_SmOnHomingDone(&sm) == MOTION_CAN_OK);
    ASSERT_TRUE(sm.state == MOTION_CAN_STATE_IDLE);

    /* IDLE -> OP_ENABLED（仅此时允许 RPDO） */
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_ENABLE, 0U) == MOTION_CAN_OK);
    ASSERT_TRUE(sm.state == MOTION_CAN_STATE_OP_ENABLED);
    ASSERT_TRUE(MotionCan_SmAllowsRpdoControl(&sm));
    ASSERT_TRUE(!MotionCan_SmIsSafeDisabled(&sm));

    /* OP_ENABLED 下禁止切模式、禁止直接回零 */
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_SET_MODE, 1U) ==
                MOTION_CAN_ERR_INVALID_TRANSITION);
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_HOMING, 0U) ==
                MOTION_CAN_ERR_INVALID_TRANSITION);

    /* OP_ENABLED -> QUICK_STOP -> IDLE */
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_QUICK_STOP, 0U) == MOTION_CAN_OK);
    ASSERT_TRUE(sm.state == MOTION_CAN_STATE_QUICK_STOP);
    ASSERT_TRUE(!MotionCan_SmAllowsRpdoControl(&sm));
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_ENABLE, 0U) ==
                MOTION_CAN_ERR_INVALID_TRANSITION);
    ASSERT_TRUE(MotionCan_SmOnQuickStopDone(&sm) == MOTION_CAN_OK);
    ASSERT_TRUE(sm.state == MOTION_CAN_STATE_IDLE);

    /* 再次使能后，收广播 SAFE_DISABLE 安全退回 IDLE */
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_ENABLE, 0U) == MOTION_CAN_OK);
    ASSERT_TRUE(MotionCan_SmOnEstop(&sm, MOTION_CAN_ESTOP_SAFE_DISABLE) == MOTION_CAN_OK);
    ASSERT_TRUE(sm.state == MOTION_CAN_STATE_IDLE);
}

static void test_fault_latch_forbids_auto_recovery_and_preserves_first_fault(void)
{
    MotionCan_StateMachine_t sm;
    MotionCan_SmInit(&sm);
    ASSERT_TRUE(MotionCan_SmOnInitComplete(&sm) == MOTION_CAN_OK);
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_ENABLE, 0U) == MOTION_CAN_OK);

    /* 1. 告警故障 STEP_LOSS_WARN 不封波、不锁存 */
    ASSERT_TRUE(MotionCan_SmOnFault(&sm, MOTION_CAN_FAULT_STEP_LOSS_WARN) == MOTION_CAN_OK);
    ASSERT_TRUE(sm.state == MOTION_CAN_STATE_OP_ENABLED);
    ASSERT_TRUE(sm.first_fault == MOTION_CAN_FAULT_NONE);
    ASSERT_TRUE(MotionCan_SmAllowsRpdoControl(&sm));

    /* 2. 致命故障立即锁存并记录首故障 */
    ASSERT_TRUE(MotionCan_SmOnFault(&sm, MOTION_CAN_FAULT_OCP_HW) == MOTION_CAN_OK);
    ASSERT_TRUE(sm.state == MOTION_CAN_STATE_FAULT_LATCHED);
    ASSERT_TRUE(MotionCan_SmIsSafeDisabled(&sm));
    ASSERT_TRUE(!MotionCan_SmAllowsRpdoControl(&sm));
    ASSERT_TRUE(sm.first_fault == MOTION_CAN_FAULT_OCP_HW);
    ASSERT_TRUE(sm.active_fault == MOTION_CAN_FAULT_OCP_HW);

    /* 3. 叠加二次故障，first_fault 必须永久保持 OCP_HW */
    ASSERT_TRUE(MotionCan_SmOnFault(&sm, MOTION_CAN_FAULT_VBUS_UVP) == MOTION_CAN_OK);
    ASSERT_TRUE(sm.first_fault == MOTION_CAN_FAULT_OCP_HW);
    ASSERT_TRUE(sm.active_fault == MOTION_CAN_FAULT_VBUS_UVP);

    /* 4. 故障源尚未消除时，FAULT_RESET 必须被拒收 */
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_FAULT_RESET, 0U) ==
                MOTION_CAN_ERR_INVALID_TRANSITION);
    ASSERT_TRUE(sm.state == MOTION_CAN_STATE_FAULT_LATCHED);

    /* 5. 物理故障消除后，严禁自动恢复，必须仍锁在 FAULT_LATCHED */
    MotionCan_SmSetFaultConditionPresent(&sm, false);
    ASSERT_TRUE(sm.state == MOTION_CAN_STATE_FAULT_LATCHED);
    ASSERT_TRUE(MotionCan_SmIsSafeDisabled(&sm));

    /* 6. 锁存态严禁被 ENABLE / DISABLE / HOMING / QUICK_STOP / SET_MODE / SAFE_DISABLE 绕过 */
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_ENABLE, 0U) ==
                MOTION_CAN_ERR_INVALID_TRANSITION);
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_DISABLE, 0U) ==
                MOTION_CAN_ERR_INVALID_TRANSITION);
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_HOMING, 0U) ==
                MOTION_CAN_ERR_INVALID_TRANSITION);
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_QUICK_STOP, 0U) ==
                MOTION_CAN_ERR_INVALID_TRANSITION);
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_SET_MODE, 1U) ==
                MOTION_CAN_ERR_INVALID_TRANSITION);
    ASSERT_TRUE(MotionCan_SmOnEstop(&sm, MOTION_CAN_ESTOP_SAFE_DISABLE) == MOTION_CAN_OK);
    ASSERT_TRUE(sm.state == MOTION_CAN_STATE_FAULT_LATCHED);

    /* 7. 仅当故障已消除且收到显式 FAULT_RESET，退回 IDLE（非直接运行），并清故障码 */
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_FAULT_RESET, 0U) == MOTION_CAN_OK);
    ASSERT_TRUE(sm.state == MOTION_CAN_STATE_IDLE);
    ASSERT_TRUE(sm.first_fault == MOTION_CAN_FAULT_NONE);
    ASSERT_TRUE(sm.active_fault == MOTION_CAN_FAULT_NONE);
    ASSERT_TRUE(!MotionCan_SmAllowsRpdoControl(&sm));

    /* 8. 重新使能后，收广播 ESTOP_LATCH 直接锁存 ESTOP_BROADCAST */
    ASSERT_TRUE(MotionCan_SmOnCtrlCmd(&sm, MOTION_CAN_CTRL_ENABLE, 0U) == MOTION_CAN_OK);
    ASSERT_TRUE(MotionCan_SmOnEstop(&sm, MOTION_CAN_ESTOP_LATCH) == MOTION_CAN_OK);
    ASSERT_TRUE(sm.state == MOTION_CAN_STATE_FAULT_LATCHED);
    ASSERT_TRUE(sm.first_fault == MOTION_CAN_FAULT_ESTOP_BROADCAST);
}

int main(void)
{
    RUN_TEST(test_fault_table_and_severity);
    RUN_TEST(test_position_wire_format_and_guards);
    RUN_TEST(test_feedback_saturation_before_narrowing);
    RUN_TEST(test_mit_bounds_and_bit_layout);
    RUN_TEST(test_mit_quantization_precision_and_out_of_range);
    RUN_TEST(test_estop_emcy_and_heartbeat_codec);
    RUN_TEST(test_8byte_little_endian_frames_codec);
    RUN_TEST(test_invalid_dlc_null_and_enum_guards);
    RUN_TEST(test_cia402_legal_and_illegal_transitions);
    RUN_TEST(test_fault_latch_forbids_auto_recovery_and_preserves_first_fault);
    printf("[PASS] protocol %u groups\n", test_count);
    return test_count == 10U ? 0 : 1;
}
