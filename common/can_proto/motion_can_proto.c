#include "motion_can_proto.h"

#include <math.h>
#include <string.h>

/* 内部辅助：小端序 16-bit 无符号读写 */
static void put_u16_le(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

/* 小端序读取 16-bit 无符号整数 */
static uint16_t get_u16_le(const uint8_t *src)
{
    return (uint16_t)(((uint16_t)src[0]) | ((uint16_t)src[1] << 8U));
}

/* 内部辅助：小端序 16-bit 有符号读写（经无符号中转避免未定义行为） */
static void put_i16_le(uint8_t *dst, int16_t value)
{
    put_u16_le(dst, (uint16_t)value);
}

/* 小端序读取 16-bit 有符号整数（经无符号中转避免未定义行为） */
static int16_t get_i16_le(const uint8_t *src)
{
    return (int16_t)get_u16_le(src);
}

/* 内部辅助：小端序 32-bit 无符号读写 */
static void put_u32_le(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)((value >> 8U) & 0xFFU);
    dst[2] = (uint8_t)((value >> 16U) & 0xFFU);
    dst[3] = (uint8_t)((value >> 24U) & 0xFFU);
}

/* 小端序读取 32-bit 无符号整数 */
static uint32_t get_u32_le(const uint8_t *src)
{
    return ((uint32_t)src[0]) |
           ((uint32_t)src[1] << 8U) |
           ((uint32_t)src[2] << 16U) |
           ((uint32_t)src[3] << 24U);
}

/* 内部辅助：检查状态枚举是否合法 */
static bool is_valid_state(uint8_t raw_state)
{
    return raw_state <= (uint8_t)MOTION_CAN_STATE_FAULT_LATCHED;
}

/* 内部辅助：检查步进控制命令中的频率合法性 */
static bool is_valid_stepper_freq(MotionCan_StepperMode_t mode, uint16_t max_freq_hz)
{
    if (mode == MOTION_CAN_STEPPER_MODE_HOLD)
    {
        if (max_freq_hz == 0U)
        {
            return true;
        }
    }
    return (max_freq_hz >= MOTION_CAN_STEPPER_FREQ_MIN_HZ) &&
           (max_freq_hz <= MOTION_CAN_STEPPER_FREQ_MAX_HZ);
}

/**
 * @brief  校验单精度浮点值位于 [min_val, max_val] 内并四舍五入线性量化为 bits 位无符号整数
 * @param  value          待量化浮点物理量
 * @param  min_val        量程下界
 * @param  max_val        量程上界（须 > min_val）
 * @param  bits           量化位宽，单位：bit（如 12 或 16）
 * @param  out_quantized  输出量化后的无符号整数指针（范围 [0, 2^bits - 1]）
 * @return MOTION_CAN_OK 表示量化成功；非有限或越界时返回 MOTION_CAN_ERR_OUT_OF_RANGE
 */
static MotionCan_Status_t float_to_uint_checked(float value,
                                                float min_val,
                                                float max_val,
                                                uint8_t bits,
                                                uint32_t *out_quantized)
{
    if (!isfinite(value) || (value < min_val) || (value > max_val))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }

    const uint32_t max_q = (1UL << bits) - 1UL;
    const float span = max_val - min_val;
    const float normalized = (value - min_val) / span;
    const float scaled = normalized * (float)max_q;
    uint32_t quantized = (uint32_t)(scaled + 0.5f);
    if (quantized > max_q)
    {
        quantized = max_q;
    }

    *out_quantized = quantized;
    return MOTION_CAN_OK;
}

/**
 * @brief  将 bits 位无符号量化整数线性反量化回 [min_val, max_val] 单精度浮点物理量
 * @param  quantized  量化后的无符号整数（范围 [0, 2^bits - 1]）
 * @param  min_val    量程下界
 * @param  max_val    量程上界
 * @param  bits       量化位宽，单位：bit
 * @return 还原后的单精度浮点物理量
 */
static float uint_to_float(uint32_t quantized, float min_val, float max_val, uint8_t bits)
{
    const uint32_t max_q = (1UL << bits) - 1UL;
    const float span = max_val - min_val;
    return (((float)quantized / (float)max_q) * span) + min_val;
}

bool MotionCan_IsValidFaultCode(uint8_t raw_fault_code)
{
    switch ((MotionCan_FaultCode_t)raw_fault_code)
    {
        case MOTION_CAN_FAULT_NONE:
        case MOTION_CAN_FAULT_OCP_HW:
        case MOTION_CAN_FAULT_OCP_SW:
        case MOTION_CAN_FAULT_VBUS_OVP:
        case MOTION_CAN_FAULT_VBUS_UVP:
        case MOTION_CAN_FAULT_ADC_STALL:
        case MOTION_CAN_FAULT_CALIB_INIT:
        case MOTION_CAN_FAULT_ENCODER_ERR:
        case MOTION_CAN_FAULT_HARD_LIMIT:
        case MOTION_CAN_FAULT_STEP_LOSS_WARN:
        case MOTION_CAN_FAULT_STEP_LOSS_FATAL:
        case MOTION_CAN_FAULT_HOMING_TIMEOUT:
        case MOTION_CAN_FAULT_CAN_WDG_TIMEOUT:
        case MOTION_CAN_FAULT_ESTOP_BROADCAST:
        case MOTION_CAN_FAULT_CAN_BUS_OFF:
        case MOTION_CAN_FAULT_OVERSPEED:
        case MOTION_CAN_FAULT_INTERNAL:
            return true;
        default:
            return false;
    }
}

MotionCan_Severity_t MotionCan_GetFaultSeverity(MotionCan_FaultCode_t fault_code)
{
    if (fault_code == MOTION_CAN_FAULT_NONE)
    {
        return MOTION_CAN_SEV_NONE;
    }
    if (fault_code == MOTION_CAN_FAULT_STEP_LOSS_WARN)
    {
        return MOTION_CAN_SEV_WARN;
    }
    if (MotionCan_IsValidFaultCode((uint8_t)fault_code))
    {
        return MOTION_CAN_SEV_FATAL_LATCH;
    }
    /* 未知故障码按最高安全保守策略视为致命锁存 */
    return MOTION_CAN_SEV_FATAL_LATCH;
}

MotionCan_Status_t MotionCan_EncodeEstop(const MotionCan_EstopFrame_t *frame,
                                         uint8_t out_data[8],
                                         uint8_t *out_dlc)
{
    if ((frame == NULL) || (out_data == NULL) || (out_dlc == NULL))
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if (((frame->cmd != MOTION_CAN_ESTOP_LATCH) && (frame->cmd != MOTION_CAN_ESTOP_SAFE_DISABLE)) ||
        (frame->src_node > MOTION_CAN_NODE_MAX))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }

    memset(out_data, 0, 8U);
    out_data[0] = (uint8_t)frame->cmd;
    out_data[1] = frame->src_node;
    *out_dlc = MOTION_CAN_DLC_ESTOP;
    return MOTION_CAN_OK;
}

MotionCan_Status_t MotionCan_DecodeEstop(const uint8_t *data,
                                         uint8_t dlc,
                                         MotionCan_EstopFrame_t *out_frame)
{
    if ((data == NULL) || (out_frame == NULL))
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if (dlc != MOTION_CAN_DLC_ESTOP)
    {
        return MOTION_CAN_ERR_INVALID_DLC;
    }
    if (((data[0] != (uint8_t)MOTION_CAN_ESTOP_LATCH) &&
         (data[0] != (uint8_t)MOTION_CAN_ESTOP_SAFE_DISABLE)) ||
        (data[1] > MOTION_CAN_NODE_MAX))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }

    out_frame->cmd = (MotionCan_EstopCmd_t)data[0];
    out_frame->src_node = data[1];
    return MOTION_CAN_OK;
}

MotionCan_Status_t MotionCan_EncodeEmcy(const MotionCan_EmcyFrame_t *frame,
                                        uint8_t out_data[8],
                                        uint8_t *out_dlc)
{
    if ((frame == NULL) || (out_data == NULL) || (out_dlc == NULL))
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if ((frame->fault_code == MOTION_CAN_FAULT_NONE) ||
        !MotionCan_IsValidFaultCode((uint8_t)frame->fault_code))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }
    if (frame->severity != MotionCan_GetFaultSeverity(frame->fault_code))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }

    memset(out_data, 0, 8U);
    out_data[0] = (uint8_t)frame->fault_code;
    out_data[1] = (uint8_t)frame->severity;
    put_u16_le(&out_data[2], frame->aux_value);
    *out_dlc = MOTION_CAN_DLC_EMCY;
    return MOTION_CAN_OK;
}

MotionCan_Status_t MotionCan_DecodeEmcy(const uint8_t *data,
                                        uint8_t dlc,
                                        MotionCan_EmcyFrame_t *out_frame)
{
    if ((data == NULL) || (out_frame == NULL))
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if (dlc != MOTION_CAN_DLC_EMCY)
    {
        return MOTION_CAN_ERR_INVALID_DLC;
    }
    if ((data[0] == (uint8_t)MOTION_CAN_FAULT_NONE) || !MotionCan_IsValidFaultCode(data[0]))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }

    const MotionCan_FaultCode_t fault_code = (MotionCan_FaultCode_t)data[0];
    if (data[1] != (uint8_t)MotionCan_GetFaultSeverity(fault_code))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }

    out_frame->fault_code = fault_code;
    out_frame->severity = (MotionCan_Severity_t)data[1];
    out_frame->aux_value = get_u16_le(&data[2]);
    return MOTION_CAN_OK;
}

MotionCan_Status_t MotionCan_EncodeMitCmd(const MotionCan_MitCmdFrame_t *frame,
                                          uint8_t out_data[8],
                                          uint8_t *out_dlc)
{
    if ((frame == NULL) || (out_data == NULL) || (out_dlc == NULL))
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }

    uint32_t p_q = 0U;
    uint32_t v_q = 0U;
    uint32_t kp_q = 0U;
    uint32_t kd_q = 0U;
    uint32_t iq_q = 0U;

    if ((float_to_uint_checked(frame->p_des_rad, MOTION_CAN_MIT_P_MIN_RAD,
                               MOTION_CAN_MIT_P_MAX_RAD, 16U, &p_q) != MOTION_CAN_OK) ||
        (float_to_uint_checked(frame->v_des_rad_s, MOTION_CAN_MIT_V_MIN_RAD_S,
                               MOTION_CAN_MIT_V_MAX_RAD_S, 12U, &v_q) != MOTION_CAN_OK) ||
        (float_to_uint_checked(frame->kp, MOTION_CAN_MIT_KP_MIN,
                               MOTION_CAN_MIT_KP_MAX, 12U, &kp_q) != MOTION_CAN_OK) ||
        (float_to_uint_checked(frame->kd, MOTION_CAN_MIT_KD_MIN,
                               MOTION_CAN_MIT_KD_MAX, 12U, &kd_q) != MOTION_CAN_OK) ||
        (float_to_uint_checked(frame->iq_ff_a, MOTION_CAN_MIT_IQ_MIN_A,
                               MOTION_CAN_MIT_IQ_MAX_A, 12U, &iq_q) != MOTION_CAN_OK))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }

    /* 大端位打包：p[15:0], v[11:0], kp[11:0], kd[11:0], iq[11:0] */
    out_data[0] = (uint8_t)((p_q >> 8U) & 0xFFU);
    out_data[1] = (uint8_t)(p_q & 0xFFU);
    out_data[2] = (uint8_t)((v_q >> 4U) & 0xFFU);
    out_data[3] = (uint8_t)(((v_q & 0x0FU) << 4U) | ((kp_q >> 8U) & 0x0FU));
    out_data[4] = (uint8_t)(kp_q & 0xFFU);
    out_data[5] = (uint8_t)((kd_q >> 4U) & 0xFFU);
    out_data[6] = (uint8_t)(((kd_q & 0x0FU) << 4U) | ((iq_q >> 8U) & 0x0FU));
    out_data[7] = (uint8_t)(iq_q & 0xFFU);
    *out_dlc = MOTION_CAN_DLC_PDO;
    return MOTION_CAN_OK;
}

MotionCan_Status_t MotionCan_DecodeMitCmd(const uint8_t *data,
                                          uint8_t dlc,
                                          MotionCan_MitCmdFrame_t *out_frame)
{
    if ((data == NULL) || (out_frame == NULL))
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if (dlc != MOTION_CAN_DLC_PDO)
    {
        return MOTION_CAN_ERR_INVALID_DLC;
    }

    const uint32_t p_q = ((uint32_t)data[0] << 8U) | (uint32_t)data[1];
    const uint32_t v_q = ((uint32_t)data[2] << 4U) | ((uint32_t)data[3] >> 4U);
    const uint32_t kp_q = (((uint32_t)data[3] & 0x0FU) << 8U) | (uint32_t)data[4];
    const uint32_t kd_q = ((uint32_t)data[5] << 4U) | ((uint32_t)data[6] >> 4U);
    const uint32_t iq_q = (((uint32_t)data[6] & 0x0FU) << 8U) | (uint32_t)data[7];

    out_frame->p_des_rad = uint_to_float(p_q, MOTION_CAN_MIT_P_MIN_RAD,
                                         MOTION_CAN_MIT_P_MAX_RAD, 16U);
    out_frame->v_des_rad_s = uint_to_float(v_q, MOTION_CAN_MIT_V_MIN_RAD_S,
                                           MOTION_CAN_MIT_V_MAX_RAD_S, 12U);
    out_frame->kp = uint_to_float(kp_q, MOTION_CAN_MIT_KP_MIN, MOTION_CAN_MIT_KP_MAX, 12U);
    out_frame->kd = uint_to_float(kd_q, MOTION_CAN_MIT_KD_MIN, MOTION_CAN_MIT_KD_MAX, 12U);
    out_frame->iq_ff_a = uint_to_float(iq_q, MOTION_CAN_MIT_IQ_MIN_A,
                                       MOTION_CAN_MIT_IQ_MAX_A, 12U);
    return MOTION_CAN_OK;
}

/* 校验 0x401 单位置控制帧的位置幅值（±1000000 mrad）与限速（0 或 [10, 20944] 0.01 rad/s）合法性 */
static bool valid_position(const MotionCan_PosCmdFrame_t *frame)
{
    const uint16_t speed = frame->max_vel_crad_s;
    return (frame->target_pos_mrad >= -MOTION_CAN_POS_LIMIT_MRAD) &&
           (frame->target_pos_mrad <= MOTION_CAN_POS_LIMIT_MRAD) &&
           ((speed == 0U) || ((speed >= MOTION_CAN_POS_MIN_CRAD_S) && (speed <= MOTION_CAN_POS_MAX_CRAD_S)));
}

MotionCan_Status_t MotionCan_EncodePosCmd(const MotionCan_PosCmdFrame_t *frame,
                                         uint8_t out_data[8], uint8_t *out_dlc)
{
    if ((frame == NULL) || (out_data == NULL) || (out_dlc == NULL))
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if (!valid_position(frame))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }
    out_data[0] = frame->seq;
    out_data[1] = MOTION_CAN_POS_VER_FLAGS;
    put_u32_le(&out_data[2], (uint32_t)frame->target_pos_mrad);
    put_u16_le(&out_data[6], frame->max_vel_crad_s);
    *out_dlc = MOTION_CAN_DLC_PDO;
    return MOTION_CAN_OK;
}

MotionCan_Status_t MotionCan_DecodePosCmd(const uint8_t *data, uint8_t dlc,
                                         MotionCan_PosCmdFrame_t *out_frame)
{
    if ((data == NULL) || (out_frame == NULL))
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if (dlc != MOTION_CAN_DLC_PDO)
    {
        return MOTION_CAN_ERR_INVALID_DLC;
    }
    const uint32_t raw = get_u32_le(&data[2]);
    /* 负数按补码还原，避免超范围无符号到有符号转换。 */
    const MotionCan_PosCmdFrame_t cmd = {
        .seq = data[0],
        .target_pos_mrad = (raw <= INT32_MAX) ? (int32_t)raw : -1 - (int32_t)(UINT32_MAX - raw),
        .max_vel_crad_s = get_u16_le(&data[6])
    };
    if ((data[1] != MOTION_CAN_POS_VER_FLAGS) || !valid_position(&cmd))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }
    *out_frame = cmd;
    return MOTION_CAN_OK;
}

int16_t MotionCan_SaturateI16(float value)
{
    if (isnan(value))
    {
        return 0;
    }
    if (value >= (float)INT16_MAX)
    {
        return INT16_MAX;
    }
    if (value <= (float)INT16_MIN)
    {
        return INT16_MIN;
    }
    return (int16_t)roundf(value);
}

MotionCan_Status_t MotionCan_EncodeFocFeedback(const MotionCan_FocFeedbackFrame_t *frame,
                                               uint8_t out_data[8],
                                               uint8_t *out_dlc)
{
    if ((frame == NULL) || (out_data == NULL) || (out_dlc == NULL))
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if ((frame->seq > MOTION_CAN_SEQ_MAX) ||
        !is_valid_state((uint8_t)frame->state) ||
        !MotionCan_IsValidFaultCode((uint8_t)frame->fault_code))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }

    out_data[0] = (uint8_t)((frame->seq << 4U) | ((uint8_t)frame->state & 0x0FU));
    out_data[1] = (uint8_t)frame->fault_code;
    put_i16_le(&out_data[2], frame->pos_mrad);
    put_i16_le(&out_data[4], frame->vel_crad_s);
    put_i16_le(&out_data[6], frame->iq_ma);
    *out_dlc = MOTION_CAN_DLC_PDO;
    return MOTION_CAN_OK;
}

MotionCan_Status_t MotionCan_DecodeFocFeedback(const uint8_t *data,
                                               uint8_t dlc,
                                               MotionCan_FocFeedbackFrame_t *out_frame)
{
    if ((data == NULL) || (out_frame == NULL))
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if (dlc != MOTION_CAN_DLC_PDO)
    {
        return MOTION_CAN_ERR_INVALID_DLC;
    }

    const uint8_t raw_state = (uint8_t)(data[0] & 0x0FU);
    if (!is_valid_state(raw_state) || !MotionCan_IsValidFaultCode(data[1]))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }

    out_frame->seq = (uint8_t)((data[0] >> 4U) & 0x0FU);
    out_frame->state = (MotionCan_State_t)raw_state;
    out_frame->fault_code = (MotionCan_FaultCode_t)data[1];
    out_frame->pos_mrad = get_i16_le(&data[2]);
    out_frame->vel_crad_s = get_i16_le(&data[4]);
    out_frame->iq_ma = get_i16_le(&data[6]);
    return MOTION_CAN_OK;
}

MotionCan_Status_t MotionCan_EncodeStepperCmd(const MotionCan_StepperCmdFrame_t *frame,
                                              uint8_t out_data[8],
                                              uint8_t *out_dlc)
{
    if ((frame == NULL) || (out_data == NULL) || (out_dlc == NULL))
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if ((frame->seq > MOTION_CAN_SEQ_MAX) ||
        ((uint8_t)frame->mode > (uint8_t)MOTION_CAN_STEPPER_MODE_HOME) ||
        ((frame->flags & (uint8_t)(~MOTION_CAN_STEPPER_FLAG_VALID_MASK)) != 0U) ||
        !is_valid_stepper_freq(frame->mode, frame->max_freq_hz))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }

    out_data[0] = (uint8_t)((frame->seq << 4U) | ((uint8_t)frame->mode & 0x0FU));
    out_data[1] = frame->flags;
    put_u16_le(&out_data[2], frame->target_pos_001mm);
    put_u16_le(&out_data[4], frame->max_freq_hz);
    out_data[6] = 0U;
    out_data[7] = 0U;
    *out_dlc = MOTION_CAN_DLC_PDO;
    return MOTION_CAN_OK;
}

MotionCan_Status_t MotionCan_DecodeStepperCmd(const uint8_t *data,
                                              uint8_t dlc,
                                              MotionCan_StepperCmdFrame_t *out_frame)
{
    if ((data == NULL) || (out_frame == NULL))
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if (dlc != MOTION_CAN_DLC_PDO)
    {
        return MOTION_CAN_ERR_INVALID_DLC;
    }

    const uint8_t raw_mode = (uint8_t)(data[0] & 0x0FU);
    const uint16_t max_freq_hz = get_u16_le(&data[4]);
    if ((raw_mode > (uint8_t)MOTION_CAN_STEPPER_MODE_HOME) ||
        ((data[1] & (uint8_t)(~MOTION_CAN_STEPPER_FLAG_VALID_MASK)) != 0U) ||
        !is_valid_stepper_freq((MotionCan_StepperMode_t)raw_mode, max_freq_hz))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }

    out_frame->seq = (uint8_t)((data[0] >> 4U) & 0x0FU);
    out_frame->mode = (MotionCan_StepperMode_t)raw_mode;
    out_frame->flags = data[1];
    out_frame->target_pos_001mm = get_u16_le(&data[2]);
    out_frame->max_freq_hz = max_freq_hz;
    return MOTION_CAN_OK;
}

MotionCan_Status_t MotionCan_EncodeStepperFeedback(const MotionCan_StepperFeedbackFrame_t *frame,
                                                   uint8_t out_data[8],
                                                   uint8_t *out_dlc)
{
    if ((frame == NULL) || (out_data == NULL) || (out_dlc == NULL))
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if ((frame->seq > MOTION_CAN_SEQ_MAX) ||
        !is_valid_state((uint8_t)frame->state) ||
        !MotionCan_IsValidFaultCode((uint8_t)frame->fault_code) ||
        ((frame->io_flags & (uint8_t)(~MOTION_CAN_STEPPER_IO_VALID_MASK)) != 0U))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }

    out_data[0] = (uint8_t)((frame->seq << 4U) | ((uint8_t)frame->state & 0x0FU));
    out_data[1] = (uint8_t)frame->fault_code;
    put_u16_le(&out_data[2], frame->actual_pos_001mm);
    put_i16_le(&out_data[4], frame->step_err);
    out_data[6] = frame->io_flags;
    out_data[7] = 0U;
    *out_dlc = MOTION_CAN_DLC_PDO;
    return MOTION_CAN_OK;
}

MotionCan_Status_t MotionCan_DecodeStepperFeedback(const uint8_t *data,
                                                   uint8_t dlc,
                                                   MotionCan_StepperFeedbackFrame_t *out_frame)
{
    if ((data == NULL) || (out_frame == NULL))
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if (dlc != MOTION_CAN_DLC_PDO)
    {
        return MOTION_CAN_ERR_INVALID_DLC;
    }

    const uint8_t raw_state = (uint8_t)(data[0] & 0x0FU);
    if (!is_valid_state(raw_state) ||
        !MotionCan_IsValidFaultCode(data[1]) ||
        ((data[6] & (uint8_t)(~MOTION_CAN_STEPPER_IO_VALID_MASK)) != 0U))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }

    out_frame->seq = (uint8_t)((data[0] >> 4U) & 0x0FU);
    out_frame->state = (MotionCan_State_t)raw_state;
    out_frame->fault_code = (MotionCan_FaultCode_t)data[1];
    out_frame->actual_pos_001mm = get_u16_le(&data[2]);
    out_frame->step_err = get_i16_le(&data[4]);
    out_frame->io_flags = data[6];
    return MOTION_CAN_OK;
}

MotionCan_Status_t MotionCan_EncodeCtrl(const MotionCan_CtrlFrame_t *frame,
                                        uint8_t out_data[8],
                                        uint8_t *out_dlc)
{
    if ((frame == NULL) || (out_data == NULL) || (out_dlc == NULL))
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if (((uint8_t)frame->ctrl_cmd < (uint8_t)MOTION_CAN_CTRL_ENABLE) ||
        ((uint8_t)frame->ctrl_cmd > (uint8_t)MOTION_CAN_CTRL_SET_MODE))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }

    out_data[0] = (uint8_t)frame->ctrl_cmd;
    out_data[1] = frame->sub_mode;
    put_u32_le(&out_data[2], frame->param);
    out_data[6] = 0U;
    out_data[7] = 0U;
    *out_dlc = MOTION_CAN_DLC_CTRL;
    return MOTION_CAN_OK;
}

MotionCan_Status_t MotionCan_DecodeCtrl(const uint8_t *data,
                                        uint8_t dlc,
                                        MotionCan_CtrlFrame_t *out_frame)
{
    if ((data == NULL) || (out_frame == NULL))
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if (dlc != MOTION_CAN_DLC_CTRL)
    {
        return MOTION_CAN_ERR_INVALID_DLC;
    }
    if ((data[0] < (uint8_t)MOTION_CAN_CTRL_ENABLE) ||
        (data[0] > (uint8_t)MOTION_CAN_CTRL_SET_MODE))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }

    out_frame->ctrl_cmd = (MotionCan_CtrlCmd_t)data[0];
    out_frame->sub_mode = data[1];
    out_frame->param = get_u32_le(&data[2]);
    return MOTION_CAN_OK;
}

MotionCan_Status_t MotionCan_EncodeHeartbeat(const MotionCan_HeartbeatFrame_t *frame,
                                             uint8_t out_data[8],
                                             uint8_t *out_dlc)
{
    if ((frame == NULL) || (out_data == NULL) || (out_dlc == NULL))
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if (!is_valid_state((uint8_t)frame->master_state))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }

    memset(out_data, 0, 8U);
    out_data[0] = (uint8_t)frame->master_state;
    out_data[1] = frame->seq;
    *out_dlc = MOTION_CAN_DLC_HEARTBEAT;
    return MOTION_CAN_OK;
}

MotionCan_Status_t MotionCan_DecodeHeartbeat(const uint8_t *data,
                                             uint8_t dlc,
                                             MotionCan_HeartbeatFrame_t *out_frame)
{
    if ((data == NULL) || (out_frame == NULL))
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if (dlc != MOTION_CAN_DLC_HEARTBEAT)
    {
        return MOTION_CAN_ERR_INVALID_DLC;
    }
    if (!is_valid_state(data[0]))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }

    out_frame->master_state = (MotionCan_State_t)data[0];
    out_frame->seq = data[1];
    return MOTION_CAN_OK;
}

/* ======================== 精简 CiA 402 状态机实现 ======================== */

void MotionCan_SmInit(MotionCan_StateMachine_t *sm)
{
    if (sm == NULL)
    {
        return;
    }
    memset(sm, 0, sizeof(*sm));
    sm->state = MOTION_CAN_STATE_INIT;
    sm->active_fault = MOTION_CAN_FAULT_NONE;
    sm->first_fault = MOTION_CAN_FAULT_NONE;
}

MotionCan_Status_t MotionCan_SmOnInitComplete(MotionCan_StateMachine_t *sm)
{
    if (sm == NULL)
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if (sm->state != MOTION_CAN_STATE_INIT)
    {
        return MOTION_CAN_ERR_INVALID_TRANSITION;
    }
    sm->state = MOTION_CAN_STATE_IDLE;
    return MOTION_CAN_OK;
}

MotionCan_Status_t MotionCan_SmOnFault(MotionCan_StateMachine_t *sm,
                                       MotionCan_FaultCode_t fault_code)
{
    if (sm == NULL)
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if ((fault_code == MOTION_CAN_FAULT_NONE) ||
        !MotionCan_IsValidFaultCode((uint8_t)fault_code))
    {
        return MOTION_CAN_ERR_OUT_OF_RANGE;
    }

    /* 告警级故障不触发封波与状态锁存 */
    if (MotionCan_GetFaultSeverity(fault_code) == MOTION_CAN_SEV_WARN)
    {
        return MOTION_CAN_OK;
    }

    /* 致命故障单向锁存，永久保留首次根因故障直至合法复位 */
    if (sm->first_fault == MOTION_CAN_FAULT_NONE)
    {
        sm->first_fault = fault_code;
    }
    sm->active_fault = fault_code;
    sm->fault_condition_present = true;
    sm->state = MOTION_CAN_STATE_FAULT_LATCHED;
    return MOTION_CAN_OK;
}

void MotionCan_SmSetFaultConditionPresent(MotionCan_StateMachine_t *sm, bool is_present)
{
    if (sm == NULL)
    {
        return;
    }
    /* 仅刷新物理故障源是否消除，绝不自动退出 FAULT_LATCHED */
    sm->fault_condition_present = is_present;
}

MotionCan_Status_t MotionCan_SmOnEstop(MotionCan_StateMachine_t *sm,
                                       MotionCan_EstopCmd_t estop_cmd)
{
    if (sm == NULL)
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if (estop_cmd == MOTION_CAN_ESTOP_LATCH)
    {
        return MotionCan_SmOnFault(sm, MOTION_CAN_FAULT_ESTOP_BROADCAST);
    }
    if (estop_cmd == MOTION_CAN_ESTOP_SAFE_DISABLE)
    {
        /* 已处于故障锁存时禁止通过 SAFE_DISABLE 降级清除锁存 */
        if (sm->state == MOTION_CAN_STATE_FAULT_LATCHED)
        {
            return MOTION_CAN_OK;
        }
        if ((sm->state == MOTION_CAN_STATE_OP_ENABLED) ||
            (sm->state == MOTION_CAN_STATE_HOMING) ||
            (sm->state == MOTION_CAN_STATE_QUICK_STOP))
        {
            sm->state = MOTION_CAN_STATE_IDLE;
        }
        return MOTION_CAN_OK;
    }
    return MOTION_CAN_ERR_OUT_OF_RANGE;
}

MotionCan_Status_t MotionCan_SmOnCtrlCmd(MotionCan_StateMachine_t *sm,
                                         MotionCan_CtrlCmd_t cmd,
                                         uint8_t sub_mode)
{
    if (sm == NULL)
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }

    switch (cmd)
    {
        case MOTION_CAN_CTRL_ENABLE:
            if (sm->state == MOTION_CAN_STATE_IDLE)
            {
                sm->state = MOTION_CAN_STATE_OP_ENABLED;
                return MOTION_CAN_OK;
            }
            return MOTION_CAN_ERR_INVALID_TRANSITION;

        case MOTION_CAN_CTRL_DISABLE:
            if ((sm->state == MOTION_CAN_STATE_IDLE) ||
                (sm->state == MOTION_CAN_STATE_HOMING) ||
                (sm->state == MOTION_CAN_STATE_OP_ENABLED) ||
                (sm->state == MOTION_CAN_STATE_QUICK_STOP))
            {
                sm->state = MOTION_CAN_STATE_IDLE;
                return MOTION_CAN_OK;
            }
            return MOTION_CAN_ERR_INVALID_TRANSITION;

        case MOTION_CAN_CTRL_QUICK_STOP:
            if ((sm->state == MOTION_CAN_STATE_OP_ENABLED) ||
                (sm->state == MOTION_CAN_STATE_HOMING))
            {
                sm->state = MOTION_CAN_STATE_QUICK_STOP;
                return MOTION_CAN_OK;
            }
            return MOTION_CAN_ERR_INVALID_TRANSITION;

        case MOTION_CAN_CTRL_FAULT_RESET:
            if ((sm->state == MOTION_CAN_STATE_FAULT_LATCHED) && !sm->fault_condition_present)
            {
                sm->active_fault = MOTION_CAN_FAULT_NONE;
                sm->first_fault = MOTION_CAN_FAULT_NONE;
                sm->state = MOTION_CAN_STATE_IDLE;
                return MOTION_CAN_OK;
            }
            return MOTION_CAN_ERR_INVALID_TRANSITION;

        case MOTION_CAN_CTRL_HOMING:
            if (sm->state == MOTION_CAN_STATE_IDLE)
            {
                sm->state = MOTION_CAN_STATE_HOMING;
                return MOTION_CAN_OK;
            }
            return MOTION_CAN_ERR_INVALID_TRANSITION;

        case MOTION_CAN_CTRL_SET_MODE:
            if (sm->state == MOTION_CAN_STATE_IDLE)
            {
                sm->sub_mode = sub_mode;
                return MOTION_CAN_OK;
            }
            return MOTION_CAN_ERR_INVALID_TRANSITION;

        default:
            return MOTION_CAN_ERR_OUT_OF_RANGE;
    }
}

MotionCan_Status_t MotionCan_SmOnHomingDone(MotionCan_StateMachine_t *sm)
{
    if (sm == NULL)
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if (sm->state != MOTION_CAN_STATE_HOMING)
    {
        return MOTION_CAN_ERR_INVALID_TRANSITION;
    }
    sm->state = MOTION_CAN_STATE_IDLE;
    return MOTION_CAN_OK;
}

MotionCan_Status_t MotionCan_SmOnQuickStopDone(MotionCan_StateMachine_t *sm)
{
    if (sm == NULL)
    {
        return MOTION_CAN_ERR_NULL_PTR;
    }
    if (sm->state != MOTION_CAN_STATE_QUICK_STOP)
    {
        return MOTION_CAN_ERR_INVALID_TRANSITION;
    }
    sm->state = MOTION_CAN_STATE_IDLE;
    return MOTION_CAN_OK;
}

bool MotionCan_SmAllowsRpdoControl(const MotionCan_StateMachine_t *sm)
{
    if (sm == NULL)
    {
        return false;
    }
    return sm->state == MOTION_CAN_STATE_OP_ENABLED;
}

bool MotionCan_SmIsSafeDisabled(const MotionCan_StateMachine_t *sm)
{
    if (sm == NULL)
    {
        return true;
    }
    return (sm->state == MOTION_CAN_STATE_INIT) ||
           (sm->state == MOTION_CAN_STATE_IDLE) ||
           (sm->state == MOTION_CAN_STATE_FAULT_LATCHED);
}
