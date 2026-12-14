/*
 * UART1 驱动：115200 8N1，中断收发。
 * RX 直接灌入统一字节流（bsp_stream）；TX 使用中断驱动的发送队列。
 */
#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdbool.h>
#include <stdint.h>

void bsp_uart_init(void);
void bsp_uart_isr(void); /* USART1_IRQHandler 调用 */

/* 发送队列：满返回 false（调用方跳过） */
bool bsp_uart_tx_queue(const uint8_t *data, uint16_t len);

#endif /* BSP_UART_H */
