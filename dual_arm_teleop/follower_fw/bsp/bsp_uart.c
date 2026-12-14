#include "bsp_uart.h"

#include "stm32f4xx.h"

#include "bsp.h"
#include "bsp_stream.h"

#define UART_TX_SIZE 512

static volatile uint8_t g_tx[UART_TX_SIZE];
static volatile uint16_t g_tx_head; /* 主循环写 */
static volatile uint16_t g_tx_tail; /* ISR 读 */

void bsp_uart_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;

    g_tx_head = g_tx_tail = 0;

    /* 115200 @ 84MHz：USARTDIV=729.1667 → BRR=(729<<4)|3，误差 0.003% */
    USART1->BRR = (729U << 4) | 3U;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
}

void bsp_uart_isr(void)
{
    uint32_t sr = USART1->SR;

    if (sr & USART_SR_RXNE) {
        uint8_t b = (uint8_t)USART1->DR; /* 读 DR 同时清 RXNE */
        bsp_stream_rx_push(b);
    }

    /* 溢出错误：读 SR+DR 清除 */
    if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
        (void)USART1->DR;
    }

    if (sr & USART_SR_TXE) {
        if (g_tx_head != g_tx_tail) {
            USART1->DR = g_tx[g_tx_tail];
            g_tx_tail = (uint16_t)((g_tx_tail + 1) % UART_TX_SIZE);
        } else {
            USART1->CR1 &= ~USART_CR1_TXEIE; /* 队列空，关 TXE 中断 */
        }
    }
}

bool bsp_uart_tx_queue(const uint8_t *data, uint16_t len)
{
    uint16_t i;
    /* 剩余空间 */
    uint16_t free_cnt = (uint16_t)(UART_TX_SIZE - 1 -
                                   (uint16_t)((g_tx_head - g_tx_tail) % UART_TX_SIZE));
    if (len > free_cnt) return false;

    for (i = 0; i < len; i++) {
        g_tx[g_tx_head] = data[i];
        g_tx_head = (uint16_t)((g_tx_head + 1) % UART_TX_SIZE);
    }
    /* 重开 TXE 中断（若已被关） */
    USART1->CR1 |= USART_CR1_TXEIE;
    return true;
}
