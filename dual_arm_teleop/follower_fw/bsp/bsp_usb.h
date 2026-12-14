/*
 * USB 虚拟串口（CDC）：TinyUSB 设备栈 + STM32F407 OTG_FS（PA11/PA12）。
 * PC 侧呈现为 /dev/ttyACMx，与 UART1 同一套二进制协议。
 * VBUS 检测保持关闭（F407 复位默认 NOVBUSSENS=1），PA9 留给 UART1_TX。
 */
#ifndef BSP_USB_H
#define BSP_USB_H

#include <stdbool.h>
#include <stdint.h>

void bsp_usb_init(void);
void bsp_usb_poll(void); /* 主循环调用：tud_task() */
bool bsp_usb_connected(void);
bool bsp_usb_tx(const uint8_t *data, uint16_t len);
void bsp_usb_irq(void); /* OTG_FS_IRQHandler → tud_int_handler */

#endif /* BSP_USB_H */
