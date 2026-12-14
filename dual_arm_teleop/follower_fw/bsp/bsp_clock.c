/*
 * 时钟树：HSE 12MHz（大疆 C 板外部晶振）→ PLL 168MHz
 *   PLLM=12, PLLN=336, PLLP=2 → 168MHz；PLLQ=7 → 48MHz
 *   AHB=/1 (168M), APB2=/2 (84M), APB1=/4 (42M)，Flash 5WS
 */
#include "stm32f4xx.h"

void bsp_clock_init(void)
{
    /* 1. 开 HSE */
    RCC->CR |= RCC_CR_HSEON;
    while (!(RCC->CR & RCC_CR_HSERDY)) {
    }

    /* 2. 配置 PLL（此时还未切源） */
    RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSE | (12U << RCC_PLLCFGR_PLLM_Pos) |
                   (336U << RCC_PLLCFGR_PLLN_Pos) |
                   (0U << RCC_PLLCFGR_PLLP_Pos) /* 00 → /2 */ |
                   (7U << RCC_PLLCFGR_PLLQ_Pos);

    /* 3. 开 PLL */
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) {
    }

    /* 4. Flash 等待周期（切 168MHz 前必须设好） */
    FLASH->ACR = FLASH_ACR_LATENCY_5WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN |
                 FLASH_ACR_DCEN;

    /* 5. 切系统时钟：HPRE=/1, PPRE1=/4, PPRE2=/2, SW=PLL（单次写，同时生效） */
    RCC->CFGR = RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV4 |
                RCC_CFGR_PPRE2_DIV2 | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
    }

    SystemCoreClock = 168000000U;
}
