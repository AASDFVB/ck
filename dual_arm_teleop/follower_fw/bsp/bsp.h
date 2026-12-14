/*
 * BSP 接口：应用层唯一依赖的硬件抽象。
 * STM32 实现位于 bsp 目录下各 .c 文件；host_test 用 mock_bsp.c 提供相同接口。
 */
#ifndef BSP_H
#define BSP_H

#include <stdbool.h>
#include <stdint.h>

#define CAN_BUS_1 1
#define CAN_BUS_2 2

typedef struct {
    uint32_t can_id;
    uint8_t data[8];
} can_frame_t;

/* LED 模式：0 灭 1 常亮 2 慢闪 3 快闪 */
#define LED_OFF 0
#define LED_ON 1
#define LED_SLOW 2
#define LED_FAST 3

void bsp_init(void);
uint32_t bsp_millis(void);

/* 1 kHz 控制节拍：每个 1ms 返回一次 true（由 TIM6 中断置标志） */
bool bsp_tick_poll(void);

/* CAN：发送（阻塞选择空闲邮箱） */
void bsp_can_send(uint8_t bus, uint32_t can_id, const uint8_t data[8]);
/* CAN 接收队列（RX 中断入队，主循环出队） */
uint16_t bsp_can_pending(uint8_t bus);
bool bsp_can_pop(uint8_t bus, can_frame_t *out);

/* ---- 统一字节流（UART1 + USB-CDC 合并） ---- */
/* RX：ISR 上下文 push（UART 中断/OTG 中断），主循环消费 */
void bsp_stream_rx_push(uint8_t b);
uint16_t bsp_stream_rx_count(void);
uint8_t bsp_stream_rx_read(void);
/* TX：发到 UART1（始终）+ USB-CDC（若已连接）；任一成功返回 true */
bool bsp_stream_tx_write(const uint8_t *data, uint16_t len);

/* ---- USB CDC ---- */
void bsp_usb_init(void);
void bsp_usb_poll(void); /* 主循环每圈调用（tud_task） */
bool bsp_usb_connected(void);
bool bsp_usb_tx(const uint8_t *data, uint16_t len);
void bsp_usb_irq(void); /* OTG_FS_IRQHandler */

void bsp_led_set(uint8_t mode);
void bsp_led_set_raw(bool on); /* 由 bsp_gpio.c 实现 */

#endif /* BSP_H */
