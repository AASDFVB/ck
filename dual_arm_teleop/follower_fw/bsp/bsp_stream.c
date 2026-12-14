/*
 * 统一字节流：UART1 与 USB-CDC 的 RX 合并，TX 双路发送。
 * 应用层只面对这一个接口（bsp.h 中声明）。
 */
#include "bsp.h"
#include "bsp_stream.h"
#include "bsp_uart.h"
#include "bsp_usb.h"

#define STREAM_RX_SIZE 1024

static volatile uint8_t g_rx[STREAM_RX_SIZE];
static volatile uint16_t g_rx_head;
static volatile uint16_t g_rx_tail;

void bsp_stream_rx_push(uint8_t b)
{
    uint16_t next = (uint16_t)((g_rx_head + 1) % STREAM_RX_SIZE);
    if (next != g_rx_tail) {
        g_rx[g_rx_head] = b;
        g_rx_head = next;
    }
    /* 满则丢字节（协议靠 SOF+CRC 恢复同步） */
}

uint16_t bsp_stream_rx_count(void)
{
    return (uint16_t)((g_rx_head - g_rx_tail) % STREAM_RX_SIZE);
}

uint8_t bsp_stream_rx_read(void)
{
    uint8_t b = g_rx[g_rx_tail];
    g_rx_tail = (uint16_t)((g_rx_tail + 1) % STREAM_RX_SIZE);
    return b;
}

bool bsp_stream_tx_write(const uint8_t *data, uint16_t len)
{
    bool uart_ok = bsp_uart_tx_queue(data, len);
    bool usb_ok = bsp_usb_connected() ? bsp_usb_tx(data, len) : false;
    return uart_ok || usb_ok;
}
