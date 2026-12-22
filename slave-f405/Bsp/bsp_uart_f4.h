#ifndef BSP_UART_F4_H
#define BSP_UART_F4_H

#include <stdbool.h>
#include <stdint.h>

int UartF4_Read(void);
bool UartF4_Write(uint8_t byte);

#endif
