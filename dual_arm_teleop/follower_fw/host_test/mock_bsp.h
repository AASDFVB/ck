/*
 * mock BSP：在 x86 上提供 bsp.h 全部接口，驱动 app.c 跑完整逻辑。
 */
#ifndef MOCK_BSP_H
#define MOCK_BSP_H

#include <stdint.h>

#include "../bsp/bsp.h"

/* CAN TX 捕获 */
typedef struct {
    uint8_t bus;
    can_frame_t f;
} can_tx_t;

extern can_tx_t g_can_tx[1024];
extern int g_can_tx_count;

/* UART TX 捕获（板→PC 字节流） */
extern uint8_t g_uart_tx[8192];
extern int g_uart_tx_len;

void mock_reset(void);
void mock_set_time(uint32_t ms);
void mock_advance_time(uint32_t ms); /* 时间推进并产生等量 1ms 节拍 */
void mock_push_ticks(uint32_t n);

void mock_can_tx_clear(void);
void mock_uart_tx_clear(void);

/* 注入电机反馈（板侧 CAN RX） */
void mock_can_rx_push(uint8_t bus, uint32_t can_id, const uint8_t data[8]);

/* 注入 PC→板 UART 字节 */
void mock_uart_rx_push(const uint8_t *data, int len);

#endif /* MOCK_BSP_H */
