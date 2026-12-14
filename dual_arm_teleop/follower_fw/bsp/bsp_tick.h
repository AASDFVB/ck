/*
 * 系统节拍：SysTick 1ms（bsp_millis）+ TIM6 1kHz 控制节拍标志。
 */
#ifndef BSP_TICK_H
#define BSP_TICK_H

#include <stdbool.h>
#include <stdint.h>

void bsp_tick_init(void);
void bsp_systick_isr(void);
void bsp_tim6_isr(void);

#endif /* BSP_TICK_H */
