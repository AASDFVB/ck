/*
 * bxCAN 驱动：CAN1/CAN2 @1Mbps，FIFO0 接收中断，环形缓冲。
 * 滤波器：CAN1 收 0x10-0x1F（j0-j3 反馈），CAN2 收 0x10-0x1F（j4-j6 反馈），
 * 使能自动离线恢复（ABOM）。
 */
#ifndef BSP_CAN_H
#define BSP_CAN_H

#include <stdbool.h>
#include <stdint.h>

#include "bsp.h"

void bsp_can_init(void);
/* 中断服务（bsp_isr.c 调用） */
void bsp_can1_rx0_isr(void);
void bsp_can2_rx0_isr(void);

/* 诊断计数器（STATUS 上报用） */
uint16_t bsp_can_rx_cnt(uint8_t bus);     /* 收到的帧数（饱和） */
uint16_t bsp_can_tx_drop(uint8_t bus);    /* 邮箱等待超时丢弃数 */
uint32_t bsp_can_esr(uint8_t bus);        /* ESR：TEC[23:16] REC[31:24] LEC[7:4] */

#endif /* BSP_CAN_H */
