#ifndef TEST_MASTER_CLI_H
#define TEST_MASTER_CLI_H

#include "bsp_can_g0.h"
#include <assert.h>
#include <string.h>

/* 单线程执行真实控制拍，替代任务调度、消息队列存储和 CAN 外设。 */
#define MASTER_TASKS_HOST_TEST
typedef void *osThreadId_t;
typedef void *osMessageQueueId_t;
typedef int osStatus_t;
typedef uint32_t TickType_t;
typedef uint32_t StackType_t;
typedef struct { const char *name; unsigned priority, stack_size; } osThreadAttr_t;
enum { osOK, osPriorityRealtime, osPriorityAboveNormal };
#define osFlagsError (1U << 31U)
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#define pdMS_TO_TICKS(ms) (ms)
#define xTaskGetTickCount() 0U
#define vTaskDelayUntil(wake, period) ((void)(wake))
typedef void *TaskHandle_t;
#define uxTaskGetStackHighWaterMark(handle) ((void)(handle), 0U)
#define osThreadGetId() NULL
#define osThreadFlagsWait(flags, mode, timeout) 0U
#define osThreadNew(fn, arg, attr) ((void)(fn), (void *)(attr))
#define osDelay(ms) ((void)0)
static uint32_t cli_flags;
#define osThreadFlagsSet(id, flags) (cli_flags |= (flags))
static uint8_t cli_queue[8][64];
static unsigned cli_depth, cli_item_bytes;
static void *osMessageQueueNew(unsigned capacity, unsigned size, const void *attr)
{
    (void)attr;
    assert(capacity == 8U && size <= sizeof(cli_queue[0]));
    cli_item_bytes = size;
    cli_depth = 0U;
    return cli_queue;
}
#define osMessageQueueGetCount(queue) (cli_depth)
#define osMessageQueueReset(queue) (cli_depth = 0U)
static osStatus_t osMessageQueuePut(void *queue, const void *item, unsigned priority, unsigned timeout)
{
    (void)queue;
    (void)priority;
    (void)timeout;
    if (cli_depth == 8U) { return -1; }
    memcpy(cli_queue[cli_depth++], item, cli_item_bytes);
    return osOK;
}
static osStatus_t osMessageQueueGet(void *queue, void *item, void *priority, unsigned timeout)
{
    (void)queue;
    (void)priority;
    (void)timeout;
    if (!cli_depth) { return -1; }
    memcpy(item, cli_queue[0], cli_item_bytes);
    --cli_depth;
    memmove(cli_queue[0], cli_queue[1], cli_depth * sizeof(cli_queue[0]));
    return osOK;
}

static CanStatus_t port_status;
static uint32_t port_time, control_frames, enable_frames, disable_frames;
static uint32_t axis_off_frames[2], motion_frames[2];
static void (*before_release)(const char *);
bool BSP_CanG0_Start(CanReceive_t rx, CanNotify_t notify) { (void)rx; (void)notify; return true; }
uint32_t BSP_CanG0_NowMs(void) { return port_time; }
void BSP_CanG0_Poll(void) {}
void BSP_CanG0_Status(CanStatus_t *s) { *s = port_status; }
uint32_t BSP_CanG0_TakeAlerts(void) { return 0U; }
void BSP_CanG0_SendEstopUrgent(void) {}
void BSP_CanG0_CancelOrdinary(void) {}
void BSP_CanG0_Trip(uint8_t source)
{
    assert(source == MOTION_CAN_NODE_FOC_G431);
    port_status.latched = true;
    ++port_status.gen;
}
bool BSP_CanG0_Release(uint32_t gen)
{
    if (before_release) { before_release("enable 1\n"); }
    if (!port_status.latched || port_status.gen != gen) { return false; }
    port_status.latched = false;
    return true;
}
bool BSP_CanG0_TrySend(const CanRequest_t *request)
{
    if (request->id == MOTION_CAN_ID_RPDO2_POS_FOC) { ++motion_frames[0]; }
    if (request->id == MOTION_CAN_ID_RPDO1_STEPPER) { ++motion_frames[1]; }
    if ((request->id == MOTION_CAN_ID_CTRL_FOC || request->id == MOTION_CAN_ID_CTRL_STEPPER) &&
        request->data[0] == MOTION_CAN_CTRL_DISABLE) {
        ++axis_off_frames[request->id == MOTION_CAN_ID_CTRL_FOC ? 0 : 1];
    }
    if (request->id == MOTION_CAN_ID_CTRL_FOC)
    {
        ++control_frames;
        if (request->data[0] == MOTION_CAN_CTRL_ENABLE) { ++enable_frames; }
    }
    if (request->id == MOTION_CAN_ID_ESTOP && request->data[0] == MOTION_CAN_ESTOP_SAFE_DISABLE)
    {
        ++disable_frames;
    }
    if (request->token)
    {
        port_status.token = request->token;
        port_status.done_ms = port_time + 1U;
        port_status.done_gen = request->gen;
        port_status.sent = true;
    }
    return true;
}

#endif
