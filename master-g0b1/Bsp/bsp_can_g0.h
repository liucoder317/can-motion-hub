#ifndef BSP_CAN_G0_H
#define BSP_CAN_G0_H

#include "bsp_can_g0_core.h"

#define CAN_ALERT_FATAL  1U
#define CAN_ALERT_LOST   2U
#define CAN_ALERT_BO     4U
#define CAN_ALERT_RETRY  8U

/* 接收回调在中断中复制数据。只有新致命事件返回 true。 */
typedef bool (*CanReceive_t)(uint16_t id, uint8_t dlc, const uint8_t *data,
                             uint32_t ms, uint32_t gen, bool latched);
typedef void (*CanNotify_t)(uint32_t flags);

typedef struct
{
    uint32_t gen, token, done_gen, done_ms;
    bool sent, latched, offline, quiet;
    CanBoState_t bo;
    uint8_t tec, rec, lec;
    uint32_t lost, bus_off, throttled, requested, enqueued, completed, retry_timeout;
} CanStatus_t;

bool BSP_CanG0_Start(CanReceive_t receive, CanNotify_t notify);
uint32_t BSP_CanG0_NowMs(void);
void BSP_CanG0_Poll(void);
void BSP_CanG0_Status(CanStatus_t *status);
uint32_t BSP_CanG0_TakeAlerts(void);
void BSP_CanG0_Trip(uint8_t source);
void BSP_CanG0_SendEstopUrgent(void);
void BSP_CanG0_CancelOrdinary(void);
bool BSP_CanG0_TrySend(const CanRequest_t *request);
bool BSP_CanG0_Release(uint32_t gen);
void BSP_CanG0_Panic(void);

#endif
