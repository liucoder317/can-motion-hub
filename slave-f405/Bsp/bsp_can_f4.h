#ifndef BSP_CAN_F4_H
#define BSP_CAN_F4_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_can_f4_core.h"

typedef struct {
    uint32_t order, ms, fence;
    uint16_t id;
    uint8_t dlc, data[8];
} CanF4Rx_t;

bool CanF4_Start(void);
void CanF4_RxIrq(void);
void CanF4_ErrorIrq(void);
bool CanF4_Pop(CanF4Rx_t *frame);
uint32_t CanF4_Fence(void);
bool CanF4_BusOff(void);
void CanF4_Poll(CanF4Core_t *core, uint32_t now);
bool CanF4_Send(CanF4Core_t *core, const uint8_t *pdo);

#endif
