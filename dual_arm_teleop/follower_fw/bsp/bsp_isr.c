/*
 * 中断服务函数 + BSP 总初始化。
 * startup_stm32f407xx.s 中的弱符号在这里覆盖。
 */
#include "stm32f4xx.h"

#include "bsp.h"
#include "bsp_can.h"
#include "bsp_tick.h"
#include "bsp_uart.h"
#include "bsp_usb.h"

void bsp_clock_init(void);
void bsp_gpio_init(void);

void bsp_init(void)
{
    bsp_clock_init();
    bsp_gpio_init();
    bsp_tick_init();
    bsp_uart_init();
    bsp_can_init();
    bsp_usb_init();

    NVIC_SetPriority(CAN1_RX0_IRQn, 0);
    NVIC_SetPriority(CAN2_RX0_IRQn, 1);
    NVIC_SetPriority(USART1_IRQn, 2);

    NVIC_EnableIRQ(CAN1_RX0_IRQn);
    NVIC_EnableIRQ(CAN2_RX0_IRQn);
    NVIC_EnableIRQ(USART1_IRQn);
    NVIC_EnableIRQ(TIM6_DAC_IRQn);
}

void CAN1_RX0_IRQHandler(void) { bsp_can1_rx0_isr(); }
void CAN2_RX0_IRQHandler(void) { bsp_can2_rx0_isr(); }
void USART1_IRQHandler(void) { bsp_uart_isr(); }
void TIM6_DAC_IRQHandler(void) { bsp_tim6_isr(); }
void SysTick_Handler(void) { bsp_systick_isr(); }
void OTG_FS_IRQHandler(void) { bsp_usb_irq(); }

/* 硬件错误：绿灯以约 3Hz 明暗交替闪烁（区别于"待机常亮"），停在死循环 */
void HardFault_Handler(void)
{
    for (;;) {
        bsp_led_set_raw(true);
        for (volatile uint32_t i = 0; i < 800000u; i++) {
        }
        bsp_led_set_raw(false);
        for (volatile uint32_t i = 0; i < 800000u; i++) {
        }
    }
}
