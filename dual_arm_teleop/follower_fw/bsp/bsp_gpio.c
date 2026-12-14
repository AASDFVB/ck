/*
 * GPIO 与复用配置（大疆 C 板）：
 *   CAN1 : PD0(RX, AF9) / PD1(TX, AF9)
 *   CAN2 : PB5(RX, AF9) / PB6(TX, AF9)
 *   UART1: PA9(TX, AF7) / PA10(RX, AF7)
 *   LED  : PH11（绿色，高电平点亮；RGB 为 PH12/PH11/PH10，官方例程语义）
 */
#include "stm32f4xx.h"

#include <stdbool.h>

#define AF_CAN 9U
#define AF_USART 7U

void bsp_gpio_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN |
                    RCC_AHB1ENR_GPIODEN | RCC_AHB1ENR_GPIOHEN;

    /* --- CAN1: PD0/PD1, AF9 --- */
    GPIOD->MODER |= (2U << (0 * 2)) | (2U << (1 * 2)); /* AF */
    GPIOD->AFR[0] |= (AF_CAN << (0 * 4)) | (AF_CAN << (1 * 4));
    GPIOD->OSPEEDR |= (3U << (0 * 2)) | (3U << (1 * 2));

    /* --- CAN2: PB5/PB6, AF9 --- */
    GPIOB->MODER |= (2U << (5 * 2)) | (2U << (6 * 2));
    GPIOB->AFR[0] |= (AF_CAN << (5 * 4)) | (AF_CAN << (6 * 4));
    GPIOB->OSPEEDR |= (3U << (5 * 2)) | (3U << (6 * 2));

    /* --- UART1: PA9(TX, AF7, 推挽) / PA10(RX, AF7, 上拉) --- */
    GPIOA->MODER |= (2U << (9 * 2)) | (2U << (10 * 2));
    GPIOA->AFR[1] |= (AF_USART << ((9 - 8) * 4)) | (AF_USART << ((10 - 8) * 4));
    GPIOA->OSPEEDR |= (3U << (9 * 2));
    GPIOA->OTYPER &= ~(1U << 9);
    GPIOA->PUPDR |= (1U << (10 * 2));

    /* --- LED: PH11 输出推挽，高电平点亮 --- */
    GPIOH->MODER |= (1U << (11 * 2));
    GPIOH->OTYPER &= ~(1U << 11);
    GPIOH->ODR &= ~(1U << 11); /* 初始灭 */
}

void bsp_led_set_raw(bool on)
{
    if (on)
        GPIOH->ODR |= (1U << 11); /* 高电平 = 亮（官方例程语义） */
    else
        GPIOH->ODR &= ~(1U << 11);
}
