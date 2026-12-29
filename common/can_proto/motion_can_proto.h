#ifndef MOTION_CAN_PROTO_H
#define MOTION_CAN_PROTO_H

#include <stdbool.h>
#include <stdint.h>

/* 节点编号定义 */
#define MOTION_CAN_NODE_BROADCAST (0x00U)    /* 广播 / G0B1 主站 */
#define MOTION_CAN_NODE_FOC_G431 (0x01U)     /* G431 FOC 旋转关节从站 */
#define MOTION_CAN_NODE_STEPPER_F405 (0x02U) /* F405 闭环步进直线从站 */
#define MOTION_CAN_NODE_BMS (0x03U)          /* 预留：独立低压 BMS / 电源安全监控节点 */
#define MOTION_CAN_NODE_MAX (0x7FU)          /* 标准 CANopen 兼容节点号上限 */

/* 11-bit 标准帧 CAN ID 定义（低 ID 高仲裁优先级） */
#define MOTION_CAN_ID_ESTOP (0x000U)                /* G0B1 -> All，全网急停/安全封波，DLC=2 */
#define MOTION_CAN_ID_EMCY_FOC (0x081U)             /* G431 -> G0B1，EMCY 故障抢占帧，DLC=4 */
#define MOTION_CAN_ID_EMCY_STEPPER (0x082U)         /* F405 -> G0B1，EMCY 故障抢占帧，DLC=4 */
#define MOTION_CAN_ID_EMCY_BMS (0x083U)             /* 预留：Node3 -> G0B1，BMS 故障抢占帧，DLC=4 */
#define MOTION_CAN_ID_TPDO1_FOC (0x181U)            /* G431 -> G0B1，200 Hz 实时反馈帧，DLC=8 */
#define MOTION_CAN_ID_TPDO1_STEPPER (0x182U)        /* F405 -> G0B1，100 Hz 实时反馈帧，DLC=8 */
#define MOTION_CAN_ID_TPDO1_BMS (0x183U)            /* 预留：Node3 -> G0B1，BMS 状态反馈帧，DLC=8 */
#define MOTION_CAN_ID_RPDO1_FOC (0x201U)            /* 旧版电流域 MIT 64-bit 控制帧（保留兼容，默认不开放） */
#define MOTION_CAN_ID_RPDO1_STEPPER (0x202U)        /* G0B1 -> F405，100 Hz 步进控制帧，DLC=8 */
#define MOTION_CAN_ID_RPDO1_MIT_TORQUE_FOC (0x211U) /* 预留：G431 新版力矩域 MIT 控制帧（与 0x401 互斥） */
#define MOTION_CAN_ID_CTRL_FOC (0x301U)             /* G0B1 -> G431，精简 CiA 402 管理帧，DLC=8 */
#define MOTION_CAN_ID_CTRL_STEPPER (0x302U)         /* G0B1 -> F405，精简 CiA 402 管理帧，DLC=8 */
#define MOTION_CAN_ID_RPDO2_POS_FOC (0x401U)        /* G0B1 -> G431，单位置控制帧，DLC=8 */
#define MOTION_CAN_ID_IAP_CTRL_BASE (0x500U)        /* 预留：单分区 CAN IAP 管理帧基址 (0x500 + node_id) */
#define MOTION_CAN_ID_IAP_DATA_BASE (0x520U)        /* 预留：单分区 CAN IAP 数据分片基址 (0x520 + node_id) */
#define MOTION_CAN_ID_IAP_RESP_BASE (0x540U)        /* 预留：单分区 CAN IAP 应答状态基址 (0x540 + node_id) */
#define MOTION_CAN_ID_HEARTBEAT (0x700U)            /* G0B1 -> All，10 Hz 主站保活帧，DLC=2 */

/* 各帧固定 DLC 长度定义（字节） */
#define MOTION_CAN_DLC_ESTOP (2U)
#define MOTION_CAN_DLC_EMCY (4U)
#define MOTION_CAN_DLC_PDO (8U)
#define MOTION_CAN_DLC_CTRL (8U)
#define MOTION_CAN_DLC_HEARTBEAT (2U)

/* 控制子模式与单位置指令范围 */
#define MOTION_CAN_FOC_MODE_POSITION (5U)        /* 管理帧子模式，单位置闭环 (0x401) */
#define MOTION_CAN_FOC_MODE_MIT_TORQUE (6U)      /* 预留：管理帧子模式，力矩域 MIT 阻抗 (0x211) */
#define MOTION_CAN_POS_VER_FLAGS (0x10U)         /* 版本 1，保留位全零 */
#define MOTION_CAN_POS_LIMIT_MRAD (1000000)      /* 绝对位置幅值上限，mrad */
#define MOTION_CAN_POS_MIN_CRAD_S (10U)          /* 非零限速下界，0.01 rad/s */
#define MOTION_CAN_POS_MAX_CRAD_S (20944U)       /* 限速上界，0.01 rad/s */

/* 4-bit 滚码上限 */
#define MOTION_CAN_SEQ_MAX (15U)

/* MIT 64-bit 紧凑打包物理量范围（单精度浮点） */
#define MOTION_CAN_MIT_P_MIN_RAD (-12.5f)    /* 目标位置下限 (rad) */
#define MOTION_CAN_MIT_P_MAX_RAD (12.5f)     /* 目标位置上限 (rad) */
#define MOTION_CAN_MIT_V_MIN_RAD_S (-45.0f)  /* 目标速度下限 (rad/s) */
#define MOTION_CAN_MIT_V_MAX_RAD_S (45.0f)   /* 目标速度上限 (rad/s) */
#define MOTION_CAN_MIT_KP_MIN (0.0f)         /* 位置刚度系数 kp 下限 */
#define MOTION_CAN_MIT_KP_MAX (10.0f)        /* 位置刚度系数 kp 上限 */
#define MOTION_CAN_MIT_KD_MIN (0.0f)         /* 速度阻尼系数 kd 下限 */
#define MOTION_CAN_MIT_KD_MAX (2.0f)         /* 速度阻尼系数 kd 上限 */
#define MOTION_CAN_MIT_IQ_MIN_A (-3.0f)      /* 前馈电流 iq_ff 下限 (A) */
#define MOTION_CAN_MIT_IQ_MAX_A (3.0f)       /* 前馈电流 iq_ff 上限 (A) */

/* 步进 RPDO1 合法步进频率边界 (Hz) */
#define MOTION_CAN_STEPPER_FREQ_MIN_HZ (500U)
#define MOTION_CAN_STEPPER_FREQ_MAX_HZ (5000U)

/* 步进 RPDO1 控制标志位掩码（0x202 B1） */
#define MOTION_CAN_STEPPER_FLAG_ENABLE_REQ (1U << 0) /* bit0: 使能请求 */
#define MOTION_CAN_STEPPER_FLAG_QUICK_STOP (1U << 1) /* bit1: 快停请求 */
#define MOTION_CAN_STEPPER_FLAG_VALID_MASK (0x03U)   /* 合法标志位掩码 */

/* 步进 TPDO1 IO 状态标志位掩码（0x182 B6） */
#define MOTION_CAN_STEPPER_IO_LEFT_LIMIT (1U << 0)  /* bit0: 左限位触发 */
#define MOTION_CAN_STEPPER_IO_RIGHT_LIMIT (1U << 1) /* bit1: 右限位触发 */
#define MOTION_CAN_STEPPER_IO_HOMED (1U << 2)       /* bit2: 已完成回零 */
#define MOTION_CAN_STEPPER_IO_STEP_WARN (1U << 3)   /* bit3: 丢步告警 (>20 step) */
#define MOTION_CAN_STEPPER_IO_MOVING (1U << 4)      /* bit4: 滑台运动中 */
#define MOTION_CAN_STEPPER_IO_VALID_MASK (0x1FU)    /* 合法 IO 标志位掩码 */

/* 协议编解码与状态机统一返回码 */
typedef enum
{
    MOTION_CAN_OK = 0,                     /* 成功 */
    MOTION_CAN_ERR_NULL_PTR = 1,           /* 空指针参数 */
    MOTION_CAN_ERR_INVALID_DLC = 2,        /* DLC 长度与协议定义不符 */
    MOTION_CAN_ERR_OUT_OF_RANGE = 3,       /* 物理量越界、NaN/Inf 或枚举非法 */
    MOTION_CAN_ERR_INVALID_TRANSITION = 4  /* 状态机非法跃迁（含故障锁存拦截） */
} MotionCan_Status_t;

/* 统一精简 CiA 402 状态机编码（三板共用，占用低 4 bit） */
typedef enum
{
    MOTION_CAN_STATE_INIT = 0U,          /* 上电自检与零偏校准（封波） */
    MOTION_CAN_STATE_IDLE = 1U,          /* 上电默认安全封波待机 */
    MOTION_CAN_STATE_HOMING = 2U,        /* F405 光电回零 / G431 电角度对齐 */
    MOTION_CAN_STATE_OP_ENABLED = 3U,    /* 使能运行，允许响应 RPDO1 */
    MOTION_CAN_STATE_QUICK_STOP = 4U,    /* 受控快停，停稳后落回 IDLE */
    MOTION_CAN_STATE_FAULT_LATCHED = 5U  /* 单向故障锁存，强制封波，禁止自动恢复 */
} MotionCan_State_t;

/* 故障严重等级定义 */
typedef enum
{
    MOTION_CAN_SEV_NONE = 0U,        /* 无故障 */
    MOTION_CAN_SEV_WARN = 1U,        /* 告警不封波，保持运行态并上报 EMCY */
    MOTION_CAN_SEV_FATAL_LATCH = 2U  /* 致命锁存封波，单向进入 FAULT_LATCHED */
} MotionCan_Severity_t;

/* 三板共用统一故障码（uint8_t） */
typedef enum
{
    MOTION_CAN_FAULT_NONE = 0x00U,            /* 无故障 */
    MOTION_CAN_FAULT_OCP_HW = 0x01U,          /* G431 硬件过流 Break (COMP1->TIM1) */
    MOTION_CAN_FAULT_OCP_SW = 0x02U,          /* G431 三相软件过流 */
    MOTION_CAN_FAULT_VBUS_OVP = 0x03U,        /* G431 母线过压 (>32 V) */
    MOTION_CAN_FAULT_VBUS_UVP = 0x04U,        /* G431 母线欠压 (<18 V) */
    MOTION_CAN_FAULT_ADC_STALL = 0x05U,       /* G431 20 kHz ADC 采样停摆 (>5 ms) */
    MOTION_CAN_FAULT_CALIB_INIT = 0x06U,      /* 上电校准或模拟前端/PWM 启动失败 */
    MOTION_CAN_FAULT_ENCODER_ERR = 0x07U,     /* 编码器异常 (KTH7823 / MT6701) */
    MOTION_CAN_FAULT_HARD_LIMIT = 0x08U,      /* F405 机械硬限位触发 */
    MOTION_CAN_FAULT_STEP_LOSS_WARN = 0x09U,  /* F405 丢步告警 (>20 step，不封波) */
    MOTION_CAN_FAULT_STEP_LOSS_FATAL = 0x0AU, /* F405 严重丢步急停 (>200 step) */
    MOTION_CAN_FAULT_HOMING_TIMEOUT = 0x0BU,  /* 回零 / 电角度对齐超时 */
    MOTION_CAN_FAULT_CAN_WDG_TIMEOUT = 0x0CU, /* CAN 双向看门狗超时 */
    MOTION_CAN_FAULT_ESTOP_BROADCAST = 0x0DU, /* 主站 0x000 全网急停广播锁存 */
    MOTION_CAN_FAULT_CAN_BUS_OFF = 0x0EU,     /* CAN 控制器 Bus-Off 离线故障 */
    MOTION_CAN_FAULT_OVERSPEED = 0x0FU,       /* 机械转速连续超限 */
    MOTION_CAN_FAULT_INTERNAL = 0xFFU         /* 未分类内部断言/异常故障 */
} MotionCan_FaultCode_t;

/* 0x000 全网急停广播命令编码 */
typedef enum
{
    MOTION_CAN_ESTOP_LATCH = 1U,       /* 全网急停锁存（进入 FAULT_LATCHED） */
    MOTION_CAN_ESTOP_SAFE_DISABLE = 2U /* 全网安全封波（运行态退回 IDLE，不清除已有锁存） */
} MotionCan_EstopCmd_t;

/* 0x202 步进 RPDO1 运动模式编码 */
typedef enum
{
    MOTION_CAN_STEPPER_MODE_HOLD = 0U, /* 保持当前位置 */
    MOTION_CAN_STEPPER_MODE_ABS = 1U,  /* 绝对位置定位 */
    MOTION_CAN_STEPPER_MODE_HOME = 2U  /* 回零模式 */
} MotionCan_StepperMode_t;

/* 0x301 / 0x302 精简 CiA 402 控制命令编码 */
typedef enum
{
    MOTION_CAN_CTRL_ENABLE = 1U,      /* 使能运行 (IDLE -> OP_ENABLED) */
    MOTION_CAN_CTRL_DISABLE = 2U,     /* 安全封波 (运行/回零/快停 -> IDLE) */
    MOTION_CAN_CTRL_QUICK_STOP = 3U,  /* 受控快停 (OP_ENABLED/HOMING -> QUICK_STOP) */
    MOTION_CAN_CTRL_FAULT_RESET = 4U, /* 故障复位 (FAULT_LATCHED 且故障消除 -> IDLE) */
    MOTION_CAN_CTRL_HOMING = 5U,      /* 启动回零/电角度对齐 (IDLE -> HOMING) */
    MOTION_CAN_CTRL_SET_MODE = 6U     /* 切换子模式 (仅允许在 IDLE 下执行) */
} MotionCan_CtrlCmd_t;

/* 0x000 全网急停广播帧结构体 */
typedef struct
{
    MotionCan_EstopCmd_t cmd; /* 急停命令类型 (1=急停锁存, 2=安全封波) */
    uint8_t src_node;         /* 触发源节点号 (0x00~0x7F) */
} MotionCan_EstopFrame_t;

/* 0x081 / 0x082 EMCY 故障抢占帧结构体 */
typedef struct
{
    MotionCan_FaultCode_t fault_code; /* 统一故障码 */
    MotionCan_Severity_t severity;    /* 故障严重等级 (1=告警, 2=致命锁存) */
    uint16_t aux_value;               /* 故障现场辅助值（无符号 16-bit） */
} MotionCan_EmcyFrame_t;

/* 0x201 FOC MIT 64-bit 控制帧结构体 */
typedef struct
{
    float p_des_rad;   /* 目标机械位置 (rad, [-12.5, +12.5]) */
    float v_des_rad_s; /* 目标机械转速 (rad/s, [-45.0, +45.0]) */
    float kp;          /* 位置刚度增益 ([0.0, 10.0]) */
    float kd;          /* 速度阻尼增益 ([0.0, 2.0]) */
    float iq_ff_a;     /* 前馈 q 轴电流 (A, [-3.0, +3.0]) */
} MotionCan_MitCmdFrame_t;

/* 0x401 单位置控制帧，版本字由编解码器固定。 */
typedef struct
{
    uint8_t seq;             /* 8 位递增滚码，0..255 */
    int32_t target_pos_mrad; /* 多圈目标位置，mrad */
    uint16_t max_vel_crad_s; /* 最大速度，0.01 rad/s，零表示本机默认值 */
} MotionCan_PosCmdFrame_t;

/* 0x181 FOC TPDO1 实时反馈帧结构体 */
typedef struct
{
    uint8_t seq;                      /* 4-bit 递增滚码 (0..15) */
    MotionCan_State_t state;          /* 当前精简 CiA 402 状态 (0..5) */
    MotionCan_FaultCode_t fault_code; /* 当前活动故障码 */
    int16_t pos_mrad;                 /* 机械位置 (0.001 rad) */
    int16_t vel_crad_s;               /* 机械转速 (0.01 rad/s) */
    int16_t iq_ma;                    /* 实测 Iq 电流 (0.001 A) */
} MotionCan_FocFeedbackFrame_t;

/* 0x202 步进 RPDO1 实时控制帧结构体 */
typedef struct
{
    uint8_t seq;                  /* 4-bit 递增滚码 (0..15) */
    MotionCan_StepperMode_t mode; /* 运动模式 (0=保持, 1=绝对定位, 2=回零) */
    uint8_t flags;                /* 控制标志位 (bit0=使能请求, bit1=快停) */
    uint16_t target_pos_001mm;    /* 目标位置 (0.01 mm) */
    uint16_t max_freq_hz;         /* 最大步进频率 (Hz, 500~5000；保持模式可为 0) */
} MotionCan_StepperCmdFrame_t;

/* 0x182 步进 TPDO1 实时反馈帧结构体 */
typedef struct
{
    uint8_t seq;                      /* 4-bit 递增滚码 (0..15) */
    MotionCan_State_t state;          /* 当前精简 CiA 402 状态 (0..5) */
    MotionCan_FaultCode_t fault_code; /* 当前活动故障码 */
    uint16_t actual_pos_001mm;        /* 编码器实测位置 (0.01 mm) */
    int16_t step_err;                 /* 步数偏差 (step) */
    uint8_t io_flags;                 /* IO 状态位 (bit0~bit4) */
} MotionCan_StepperFeedbackFrame_t;

/* 0x301 / 0x302 精简 CiA 402 控制管理帧结构体 */
typedef struct
{
    MotionCan_CtrlCmd_t ctrl_cmd; /* 状态机控制命令 (1..6) */
    uint8_t sub_mode;             /* 控制子模式编码 */
    uint32_t param;               /* 32-bit 附加参数 */
} MotionCan_CtrlFrame_t;

/* 0x700 主站 Heartbeat 保活帧结构体 */
typedef struct
{
    MotionCan_State_t master_state; /* 主站全局调度状态 (0..5) */
    uint8_t seq;                    /* 8-bit 递增心跳滚码 (0..255) */
} MotionCan_HeartbeatFrame_t;

/* 精简 CiA 402 状态机实例（纯逻辑、零平台依赖） */
typedef struct
{
    MotionCan_State_t state;          /* 当前状态 */
    MotionCan_FaultCode_t active_fault; /* 最近一次致命活动故障码 */
    MotionCan_FaultCode_t first_fault;  /* 首次锁存根因故障码（First-Fault Preservation） */
    uint8_t sub_mode;                 /* 当前生效的子模式 */
    bool fault_condition_present;     /* 外部物理故障源是否仍未消除 */
} MotionCan_StateMachine_t;

/**
 * @brief  判断原始字节值是否为协议已定义的合法统一故障码
 * @param  raw_fault_code  待校验的 8 位原始故障码
 * @return true 表示属于已定义故障码（含 MOTION_CAN_FAULT_NONE）；false 表示未定义码值
 */
bool MotionCan_IsValidFaultCode(uint8_t raw_fault_code);

/**
 * @brief  查询统一故障码对应的严重等级（未知故障码按保守安全策略返回致命锁存）
 * @param  fault_code  统一故障码枚举
 * @return MOTION_CAN_SEV_NONE / MOTION_CAN_SEV_WARN / MOTION_CAN_SEV_FATAL_LATCH
 */
MotionCan_Severity_t MotionCan_GetFaultSeverity(MotionCan_FaultCode_t fault_code);

/**
 * @brief  编码 0x000 全网急停/安全封波广播帧（固定 DLC=2，其余字节清零）
 * @param  frame     待编码急停帧结构体只读指针（src_node 须 <= MOTION_CAN_NODE_MAX）
 * @param  out_data  输出 8 字节 CAN 数据缓冲区
 * @param  out_dlc   输出有效载荷长度指针，单位：B（成功时写 2）
 * @return MOTION_CAN_OK 表示成功；否则返回空指针或越界错误码
 */
MotionCan_Status_t MotionCan_EncodeEstop(const MotionCan_EstopFrame_t *frame,
                                         uint8_t out_data[8],
                                         uint8_t *out_dlc);

/**
 * @brief  解码 0x000 全网急停/安全封波广播帧并校验 DLC 与命令/源节点合法性
 * @param  data       输入 CAN 原始字节数组只读指针
 * @param  dlc        输入有效载荷长度，单位：B（须严格等于 2）
 * @param  out_frame  输出解码后的急停帧结构体指针
 * @return MOTION_CAN_OK 表示成功；否则返回空指针、DLC 非法或字段越界错误码
 */
MotionCan_Status_t MotionCan_DecodeEstop(const uint8_t *data,
                                         uint8_t dlc,
                                         MotionCan_EstopFrame_t *out_frame);

/**
 * @brief  编码 0x081/0x082 EMCY 故障抢占帧（固定 DLC=4，强校验严重等级与故障码一致）
 * @param  frame     待编码 EMCY 帧结构体只读指针（禁止 fault_code == NONE）
 * @param  out_data  输出 8 字节 CAN 数据缓冲区
 * @param  out_dlc   输出有效载荷长度指针，单位：B（成功时写 4）
 * @return MOTION_CAN_OK 表示成功；否则返回空指针或越界错误码
 */
MotionCan_Status_t MotionCan_EncodeEmcy(const MotionCan_EmcyFrame_t *frame,
                                        uint8_t out_data[8],
                                        uint8_t *out_dlc);

/**
 * @brief  解码 0x081/0x082 EMCY 故障抢占帧并核对故障码与严重等级一致性
 * @param  data       输入 CAN 原始字节数组只读指针
 * @param  dlc        输入有效载荷长度，单位：B（须严格等于 4）
 * @param  out_frame  输出解码后的 EMCY 帧结构体指针
 * @return MOTION_CAN_OK 表示成功；否则返回空指针、DLC 非法或字段越界错误码
 */
MotionCan_Status_t MotionCan_DecodeEmcy(const uint8_t *data,
                                        uint8_t dlc,
                                        MotionCan_EmcyFrame_t *out_frame);

/**
 * @brief  将 0x201 FOC MIT 浮点控制量经范围校验后按大端紧凑量化打包为 8 字节（DLC=8）
 * @param  frame     待编码 MIT 控制帧（p[rad]/v[rad/s]/kp/kd/iq_ff[A] 均须有限且在协议界内）
 * @param  out_data  输出 8 字节 CAN 数据缓冲区
 * @param  out_dlc   输出有效载荷长度指针，单位：B（成功时写 8）
 * @return MOTION_CAN_OK 表示成功；任一物理量越界或非有限时返回 MOTION_CAN_ERR_OUT_OF_RANGE
 */
MotionCan_Status_t MotionCan_EncodeMitCmd(const MotionCan_MitCmdFrame_t *frame,
                                          uint8_t out_data[8],
                                          uint8_t *out_dlc);

/**
 * @brief  将 0x201 FOC MIT 8 字节紧凑位流反量化解码为单精度浮点控制量
 * @param  data       输入 8 字节 CAN 原始字节数组只读指针
 * @param  dlc        输入有效载荷长度，单位：B（须严格等于 8）
 * @param  out_frame  输出解码后的 MIT 控制帧结构体指针（rad、rad/s、A）
 * @return MOTION_CAN_OK 表示成功；否则返回空指针或 DLC 非法错误码
 */
MotionCan_Status_t MotionCan_DecodeMitCmd(const uint8_t *data,
                                          uint8_t dlc,
                                          MotionCan_MitCmdFrame_t *out_frame);

/**
 * @brief  编码 0x401 FOC 单位置控制帧（固定 DLC=8，自动填充版本字，失败不改调用方输出）
 * @param  frame     待编码位置控制帧（|target_pos_mrad| <= 1e6 mrad，限速 0 或 [10, 20944] 0.01 rad/s）
 * @param  out_data  输出 8 字节 CAN 数据缓冲区
 * @param  out_dlc   输出有效载荷长度指针，单位：B（成功时写 8）
 * @return MOTION_CAN_OK 表示成功；否则返回空指针或范围越界错误码
 */
MotionCan_Status_t MotionCan_EncodePosCmd(const MotionCan_PosCmdFrame_t *frame,
                                         uint8_t out_data[8], uint8_t *out_dlc);

/**
 * @brief  解码 0x401 FOC 单位置控制帧并校验版本字与位置/限速边界（失败保留原输出）
 * @param  data       输入 8 字节 CAN 原始字节数组只读指针
 * @param  dlc        输入有效载荷长度，单位：B（须严格等于 8）
 * @param  out_frame  输出解码后的位置控制帧结构体指针
 * @return MOTION_CAN_OK 表示成功；否则返回空指针、DLC 非法或版本/范围越界错误码
 */
MotionCan_Status_t MotionCan_DecodePosCmd(const uint8_t *data, uint8_t dlc,
                                         MotionCan_PosCmdFrame_t *out_frame);

/**
 * @brief  将已换算为协议单位的浮点反馈值先饱和到 int16_t 范围再四舍五入（NaN 回退为 0）
 * @param  value  已换算成协议定标单位的浮点值（如 mrad、0.01 rad/s、mA）
 * @return 饱和四舍五入后的有符号 16 位整数
 */
int16_t MotionCan_SaturateI16(float value);

/**
 * @brief  编码 0x181 FOC TPDO1 实时反馈帧（固定 DLC=8，小端序位置/转速/电流）
 * @param  frame     待编码 FOC 反馈帧只读指针（seq <= 15，state/fault_code 须合法）
 * @param  out_data  输出 8 字节 CAN 数据缓冲区
 * @param  out_dlc   输出有效载荷长度指针，单位：B（成功时写 8）
 * @return MOTION_CAN_OK 表示成功；否则返回空指针或越界错误码
 */
MotionCan_Status_t MotionCan_EncodeFocFeedback(const MotionCan_FocFeedbackFrame_t *frame,
                                               uint8_t out_data[8],
                                               uint8_t *out_dlc);

/**
 * @brief  解码 0x181 FOC TPDO1 实时反馈帧并校验状态枚举与故障码合法性
 * @param  data       输入 8 字节 CAN 原始字节数组只读指针
 * @param  dlc        输入有效载荷长度，单位：B（须严格等于 8）
 * @param  out_frame  输出解码后的 FOC 反馈帧结构体指针
 * @return MOTION_CAN_OK 表示成功；否则返回空指针、DLC 非法或字段越界错误码
 */
MotionCan_Status_t MotionCan_DecodeFocFeedback(const uint8_t *data,
                                               uint8_t dlc,
                                               MotionCan_FocFeedbackFrame_t *out_frame);

/**
 * @brief  编码 0x202 步进 RPDO1 实时控制帧（固定 DLC=8，校验模式、标志位与步进频率范围）
 * @param  frame     待编码步进控制帧只读指针（目标单位 0.01 mm，频率 Hz）
 * @param  out_data  输出 8 字节 CAN 数据缓冲区
 * @param  out_dlc   输出有效载荷长度指针，单位：B（成功时写 8）
 * @return MOTION_CAN_OK 表示成功；否则返回空指针或越界错误码
 */
MotionCan_Status_t MotionCan_EncodeStepperCmd(const MotionCan_StepperCmdFrame_t *frame,
                                              uint8_t out_data[8],
                                              uint8_t *out_dlc);

/**
 * @brief  解码 0x202 步进 RPDO1 实时控制帧并校验模式、标志掩码与频率边界
 * @param  data       输入 8 字节 CAN 原始字节数组只读指针
 * @param  dlc        输入有效载荷长度，单位：B（须严格等于 8）
 * @param  out_frame  输出解码后的步进控制帧结构体指针
 * @return MOTION_CAN_OK 表示成功；否则返回空指针、DLC 非法或字段越界错误码
 */
MotionCan_Status_t MotionCan_DecodeStepperCmd(const uint8_t *data,
                                              uint8_t dlc,
                                              MotionCan_StepperCmdFrame_t *out_frame);

/**
 * @brief  编码 0x182 步进 TPDO1 实时反馈帧（固定 DLC=8，校验滚码、状态、故障码与 IO 位掩码）
 * @param  frame     待编码步进反馈帧只读指针（位置 0.01 mm，偏差 step）
 * @param  out_data  输出 8 字节 CAN 数据缓冲区
 * @param  out_dlc   输出有效载荷长度指针，单位：B（成功时写 8）
 * @return MOTION_CAN_OK 表示成功；否则返回空指针或越界错误码
 */
MotionCan_Status_t MotionCan_EncodeStepperFeedback(const MotionCan_StepperFeedbackFrame_t *frame,
                                                   uint8_t out_data[8],
                                                   uint8_t *out_dlc);

/**
 * @brief  解码 0x182 步进 TPDO1 实时反馈帧并校验状态、故障码与 IO 标志掩码
 * @param  data       输入 8 字节 CAN 原始字节数组只读指针
 * @param  dlc        输入有效载荷长度，单位：B（须严格等于 8）
 * @param  out_frame  输出解码后的步进反馈帧结构体指针
 * @return MOTION_CAN_OK 表示成功；否则返回空指针、DLC 非法或字段越界错误码
 */
MotionCan_Status_t MotionCan_DecodeStepperFeedback(const uint8_t *data,
                                                   uint8_t dlc,
                                                   MotionCan_StepperFeedbackFrame_t *out_frame);

/**
 * @brief  编码 0x301/0x302 精简 CiA 402 控制管理帧（固定 DLC=8，末两保留字节置 0）
 * @param  frame     待编码控制管理帧只读指针（ctrl_cmd 须在 ENABLE..SET_MODE 之间）
 * @param  out_data  输出 8 字节 CAN 数据缓冲区
 * @param  out_dlc   输出有效载荷长度指针，单位：B（成功时写 8）
 * @return MOTION_CAN_OK 表示成功；否则返回空指针或命令越界错误码
 */
MotionCan_Status_t MotionCan_EncodeCtrl(const MotionCan_CtrlFrame_t *frame,
                                        uint8_t out_data[8],
                                        uint8_t *out_dlc);

/**
 * @brief  解码 0x301/0x302 精简 CiA 402 控制管理帧并校验控制命令范围
 * @param  data       输入 8 字节 CAN 原始字节数组只读指针
 * @param  dlc        输入有效载荷长度，单位：B（须严格等于 8）
 * @param  out_frame  输出解码后的控制管理帧结构体指针
 * @return MOTION_CAN_OK 表示成功；否则返回空指针、DLC 非法或命令越界错误码
 */
MotionCan_Status_t MotionCan_DecodeCtrl(const uint8_t *data,
                                        uint8_t dlc,
                                        MotionCan_CtrlFrame_t *out_frame);

/**
 * @brief  编码 0x700 主站 Heartbeat 保活帧（固定 DLC=2，其余字节清零）
 * @param  frame     待编码心跳帧只读指针（master_state 须为合法状态枚举）
 * @param  out_data  输出 8 字节 CAN 数据缓冲区
 * @param  out_dlc   输出有效载荷长度指针，单位：B（成功时写 2）
 * @return MOTION_CAN_OK 表示成功；否则返回空指针或状态越界错误码
 */
MotionCan_Status_t MotionCan_EncodeHeartbeat(const MotionCan_HeartbeatFrame_t *frame,
                                             uint8_t out_data[8],
                                             uint8_t *out_dlc);

/**
 * @brief  解码 0x700 主站 Heartbeat 保活帧并校验主站状态合法性
 * @param  data       输入 CAN 原始字节数组只读指针
 * @param  dlc        输入有效载荷长度，单位：B（须严格等于 2）
 * @param  out_frame  输出解码后的心跳帧结构体指针
 * @return MOTION_CAN_OK 表示成功；否则返回空指针、DLC 非法或状态越界错误码
 */
MotionCan_Status_t MotionCan_DecodeHeartbeat(const uint8_t *data,
                                             uint8_t dlc,
                                             MotionCan_HeartbeatFrame_t *out_frame);

/**
 * @brief  初始化精简 CiA 402 状态机至 MOTION_CAN_STATE_INIT 并清零活动/首因故障码
 * @param  sm  状态机实例指针（NULL 时直接忽略）
 */
void MotionCan_SmInit(MotionCan_StateMachine_t *sm);

/**
 * @brief  通知状态机上电自检/校准完成，将状态从 INIT 跃迁至安全封波 IDLE
 * @param  sm  状态机实例指针
 * @return MOTION_CAN_OK 表示跃迁成功；非 INIT 态返回 MOTION_CAN_ERR_INVALID_TRANSITION
 */
MotionCan_Status_t MotionCan_SmOnInitComplete(MotionCan_StateMachine_t *sm);

/**
 * @brief  向状态机注入故障事件：告警级保持原态，致命级单向锁存 FAULT_LATCHED 并保留首个根因故障
 * @param  sm          状态机实例指针
 * @param  fault_code  触发的统一故障码（禁止 MOTION_CAN_FAULT_NONE 或未定义码）
 * @return MOTION_CAN_OK 表示处理完成；否则返回空指针或越界错误码
 */
MotionCan_Status_t MotionCan_SmOnFault(MotionCan_StateMachine_t *sm,
                                       MotionCan_FaultCode_t fault_code);

/**
 * @brief  刷新外部物理故障源是否仍存在的标志（绝不自动解除 FAULT_LATCHED，须显式复位）
 * @param  sm          状态机实例指针（NULL 时直接忽略）
 * @param  is_present  true 表示物理故障源仍在；false 表示已消除可受理 FAULT_RESET
 */
void MotionCan_SmSetFaultConditionPresent(MotionCan_StateMachine_t *sm,
                                          bool is_present);

/**
 * @brief  处理 0x000 急停广播事件（LATCH 转故障锁存；SAFE_DISABLE 运行态退回 IDLE 且不解除既有锁存）
 * @param  sm         状态机实例指针
 * @param  estop_cmd  急停广播命令（MOTION_CAN_ESTOP_LATCH / MOTION_CAN_ESTOP_SAFE_DISABLE）
 * @return MOTION_CAN_OK 表示处理成功；否则返回空指针或命令越界错误码
 */
MotionCan_Status_t MotionCan_SmOnEstop(MotionCan_StateMachine_t *sm,
                                       MotionCan_EstopCmd_t estop_cmd);

/**
 * @brief  处理精简 CiA 402 控制命令并校验合法跃迁（含故障复位物理源消除门禁与 IDLE 切子模式约束）
 * @param  sm        状态机实例指针
 * @param  cmd       控制命令枚举（ENABLE / DISABLE / QUICK_STOP / FAULT_RESET / HOMING / SET_MODE）
 * @param  sub_mode  仅 MOTION_CAN_CTRL_SET_MODE 时写入的子模式编码
 * @return MOTION_CAN_OK 表示跃迁合法；否则返回空指针、非法跃迁或命令越界错误码
 */
MotionCan_Status_t MotionCan_SmOnCtrlCmd(MotionCan_StateMachine_t *sm,
                                         MotionCan_CtrlCmd_t cmd,
                                         uint8_t sub_mode);

/**
 * @brief  通知状态机回零/电角度对齐完成，将状态从 HOMING 退回安全封波 IDLE
 * @param  sm  状态机实例指针
 * @return MOTION_CAN_OK 表示跃迁成功；非 HOMING 态返回 MOTION_CAN_ERR_INVALID_TRANSITION
 */
MotionCan_Status_t MotionCan_SmOnHomingDone(MotionCan_StateMachine_t *sm);

/**
 * @brief  通知状态机受控快停已停稳，将状态从 QUICK_STOP 退回安全封波 IDLE
 * @param  sm  状态机实例指针
 * @return MOTION_CAN_OK 表示跃迁成功；非 QUICK_STOP 态返回 MOTION_CAN_ERR_INVALID_TRANSITION
 */
MotionCan_Status_t MotionCan_SmOnQuickStopDone(MotionCan_StateMachine_t *sm);

/**
 * @brief  查询状态机当前是否处于允许消费 RPDO 运动指令的 OP_ENABLED 状态
 * @param  sm  状态机实例只读指针（NULL 返回 false）
 * @return true 表示处于 MOTION_CAN_STATE_OP_ENABLED；false 表示禁止响应运动控制帧
 */
bool MotionCan_SmAllowsRpdoControl(const MotionCan_StateMachine_t *sm);

/**
 * @brief  查询状态机当前是否处于安全封波态（INIT / IDLE / FAULT_LATCHED 或空指针）
 * @param  sm  状态机实例只读指针（NULL 按故障安全返回 true）
 * @return true 表示处于安全封波态；false 表示处于开波或运动阶段
 */
bool MotionCan_SmIsSafeDisabled(const MotionCan_StateMachine_t *sm);

#endif /* MOTION_CAN_PROTO_H */
