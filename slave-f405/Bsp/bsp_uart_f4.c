#include "bsp_uart_f4.h"
#include "usart.h"

int UartF4_Read(void)
{
    uint32_t status = USART1->SR;
    if (!(status & (USART_SR_RXNE | USART_SR_ORE))) { return -1; }
    int byte = (int)(USART1->DR & 255U);
    return (status & (USART_SR_ORE | USART_SR_NE | USART_SR_FE)) ? -1 : byte;
}

bool UartF4_Write(uint8_t byte)
{
    if (!(USART1->SR & USART_SR_TXE)) { return false; }
    USART1->DR = byte;
    return true;
}
