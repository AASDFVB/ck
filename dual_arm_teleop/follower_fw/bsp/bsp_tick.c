#include "bsp_tick.h"

#include "stm32f4xx.h"

#include "bsp.h"

static volatile uint32_t g_millis;
static volatile uint32_t g_tick_flag; /* 1ms 计数：主循环每毫秒消费一次 */

void bsp_tick_init(void)
{
    /* SysTick 1ms（168MHz/1000 = 168000） */
    SysTick->LOAD = 168000U - 1U;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk |
                    SysTick_CTRL_ENABLE_Msk;

    /* TIM6 1kHz：APB1 定时器时钟 84MHz，PSC=84-1, ARR=1000-1 */
    RCC->APB1ENR |= RCC_APB1ENR_TIM6EN;
    TIM6->PSC = 84U - 1U;
    TIM6->ARR = 1000U - 1U;
    TIM6->DIER = TIM_DIER_UIE;
    TIM6->CR1 = TIM_CR1_CEN;

    NVIC_SetPriority(SysTick_IRQn, 4);
    NVIC_SetPriority(TIM6_DAC_IRQn, 3);
}

void bsp_systick_isr(void) { g_millis++; }

void bsp_tim6_isr(void)
{
    if (TIM6->SR & TIM_SR_UIF) {
        TIM6->SR = ~TIM_SR_UIF;
        g_tick_flag++;
    }
}

uint32_t bsp_millis(void) { return g_millis; }

bool bsp_tick_poll(void)
{
    uint32_t n;
    __disable_irq();
    n = g_tick_flag;
    if (n != 0) g_tick_flag = n - 1u;
    __enable_irq();
    return n != 0;
}
