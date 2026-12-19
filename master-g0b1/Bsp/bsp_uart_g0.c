#include "bsp_uart_g0.h"
#ifndef BSP_UART_G0_HOST_TEST
#include "usart.h"
#endif

#include <string.h>

#define LINE_BYTES 64U
#define LINE_COUNT 16U
#define TX_BYTES 1024U

/* 每端仅更新自己的游标。接收端留一个槽组装当前行。 */
static char lines[LINE_COUNT][LINE_BYTES];
static uint32_t line_epoch[LINE_COUNT];
static volatile uint32_t current_epoch;
static volatile uint32_t rx_head, rx_tail, rx_drops;
static const char *priority;
static volatile uint32_t priority_cut;
static volatile bool priority_pending;
static unsigned used;
static bool discard;
static uint8_t tx[TX_BYTES];
static volatile uint32_t tx_head, tx_tail;
static uint32_t tx_drops;

void BSP_UartG0_Start(const char *priority_line)
{
    priority = priority_line;
    USART1->RQR = USART_RQR_RXFRQ;
    USART1->ICR = USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF;
    NVIC_ClearPendingIRQ(USART1_IRQn);
    USART1->CR1 |= USART_CR1_RXNEIE_RXFNEIE;
    NVIC_EnableIRQ(USART1_IRQn);
}

void BSP_UartG0_SetEpoch(uint32_t epoch)
{
    current_epoch = epoch;
}

static void receive_byte(uint8_t byte)
{
    char *line = lines[rx_head % LINE_COUNT];
    if (byte == '\r' || byte == '\n')
    {
        if (discard) { ++rx_drops; }
        else if (used != 0U)
        {
            line[used] = '\0';
            if (strcmp(line, priority) == 0)
            {
                /* 即使普通行已满，组装槽仍能接收并锁存优先行。 */
                priority_cut = rx_head;
                priority_pending = true;
            }
            else if (rx_head - rx_tail >= LINE_COUNT - 1U) { ++rx_drops; }
            else
            {
                line_epoch[rx_head % LINE_COUNT] = current_epoch;
                __DMB();
                ++rx_head;
            }
        }
        discard = false;
        used = 0U;
    }
    else if (used >= LINE_BYTES - 1U || byte < 32U || byte > 126U)
    {
        /* 损坏或超长的命令整行丢弃，不能把尾部当作下一条命令。 */
        discard = true;
    }
    else if (!discard) { line[used++] = (char)byte; }
}

void BSP_UartG0_Irq(void)
{
    const uint32_t flags = USART1->ISR;
    if (flags & (USART_ISR_ORE | USART_ISR_NE | USART_ISR_FE | USART_ISR_PE))
    {
        discard = true;
        USART1->ICR = USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF;
    }
    if (flags & USART_ISR_RXNE_RXFNE) { receive_byte((uint8_t)USART1->RDR); }
    if ((flags & USART_ISR_TXE_TXFNF) && (USART1->CR1 & USART_CR1_TXEIE_TXFNFIE))
    {
        if (tx_tail != tx_head)
        {
            __DMB();
            USART1->TDR = tx[tx_tail % TX_BYTES];
            ++tx_tail;
        }
        if (tx_tail == tx_head) { USART1->CR1 &= ~USART_CR1_TXEIE_TXFNFIE; }
    }
}

bool BSP_UartG0_ReadLine(char *dst, unsigned size, uint32_t *epoch)
{
    if (!dst || !epoch || size < LINE_BYTES) { return false; }
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const bool urgent = priority_pending;
    if (urgent)
    {
        /* 丢弃优先行以前的旧命令，保留其后收到的新行。 */
        rx_tail = priority_cut;
        priority_pending = false;
    }
    __set_PRIMASK(mask);
    if (urgent)
    {
        *epoch = 0U;
        memcpy(dst, priority, strlen(priority) + 1U);
        return true;
    }
    if (rx_tail == rx_head) { return false; }
    __DMB();
    *epoch = line_epoch[rx_tail % LINE_COUNT];
    memcpy(dst, lines[rx_tail % LINE_COUNT], LINE_BYTES);
    __DMB();
    ++rx_tail;
    return true;
}

bool BSP_UartG0_Write(const char *text)
{
    const unsigned len = strlen(text);
    const uint32_t head = tx_head;
    if (len > TX_BYTES - (head - tx_tail))
    {
        ++tx_drops;
        return false;
    }
    for (unsigned i = 0U; i < len; ++i) { tx[(head + i) % TX_BYTES] = (uint8_t)text[i]; }
    __DMB();
    tx_head = head + len;
    USART1->CR1 |= USART_CR1_TXEIE_TXFNFIE;
    return true;
}

uint32_t BSP_UartG0_Drops(void)
{
    return rx_drops + tx_drops;
}
