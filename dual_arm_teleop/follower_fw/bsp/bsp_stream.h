/*
 * 统一字节流：UART1 与 USB-CDC 的 RX 合并进一个队列，TX 双路发送。
 * 应用层只面对这一个接口，无需关心数据来自/去往哪条物理链路。
 * （ISR 安全：RX push 由 UART/OTG 中断调用，主循环消费）
 */
#ifndef BSP_STREAM_H
#define BSP_STREAM_H

#include <stdbool.h>
#include <stdint.h>

void bsp_stream_rx_push(uint8_t b); /* ISR 上下文调用 */
uint16_t bsp_stream_rx_count(void);
uint8_t bsp_stream_rx_read(void);

/* 发送到 UART1（始终）+ USB-CDC（若已连接）。任一链路成功即返回 true */
bool bsp_stream_tx_write(const uint8_t *data, uint16_t len);

#endif /* BSP_STREAM_H */
