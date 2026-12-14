/*
 * system_stm32f4xx.c —— 最小实现
 * 系统时钟树由 bsp_clock_init() 配置（HSE 12MHz → 168MHz）。
 * SystemInit() 由 startup 调用：开 FPU、向量表定位到 Flash。
 */
#include "stm32f4xx.h"

uint32_t SystemCoreClock = 16000000U;

void SystemInit(void)
{
    /* FPU 使能 */
#if (__FPU_PRESENT == 1) && (__FPU_USED == 1)
    SCB->CPACR |= ((3UL << 10U * 2U) | (3UL << 11U * 2U)); /* CP10/CP11 full access */
#endif

    /* 向量表位于 Flash 起始 */
    SCB->VTOR = FLASH_BASE;

    SystemCoreClock = 16000000U;
}

void SystemCoreClockUpdate(void)
{
    /* bsp_clock_init() 配置完成后会直接写 SystemCoreClock = 168MHz */
}

/*
 * newlib 的 __libc_init_array 会调用 _init/_fini。
 * 不链接 crti/crtn（Debian 工具链里它们是 ARM 模式代码，Cortex-M4 只支持
 * Thumb，执行即 HardFault），这里提供 Thumb 空实现即可
 * （本固件无 C++ 静态构造/析构，无 frame_dummy 需求）。
 */
void _init(void) {}
void _fini(void) {}
