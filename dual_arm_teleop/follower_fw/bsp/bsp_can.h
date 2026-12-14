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

#endif /* BSP_CAN_H */
