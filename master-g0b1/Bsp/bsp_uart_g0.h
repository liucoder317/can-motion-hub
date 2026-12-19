#ifndef BSP_UART_G0_H
#define BSP_UART_G0_H

#include <stdbool.h>
#include <stdint.h>

/* 优先行必须是常驻的、长度小于 64 字节的非空字符串。 */
void BSP_UartG0_Start(const char *priority_line);
void BSP_UartG0_Irq(void);
/* 控制任务单写，接收中断在普通行结束时锁存。优先行不受代次限制。 */
void BSP_UartG0_SetEpoch(uint32_t epoch);
/* 仅供一个任务消费完整行、提交完整回复。队满立即返回。 */
bool BSP_UartG0_ReadLine(char *dst, unsigned size, uint32_t *epoch);
bool BSP_UartG0_Write(const char *text);
uint32_t BSP_UartG0_Drops(void);

#endif
