/*
 * 从臂固件主入口（大疆 C 板 / STM32F407IGH6）。
 * 逻辑主体在 app/ 中（app_init/app_poll），本文件只做平台装配。
 */
#include "stm32f4xx.h"

#include "../bsp/bsp.h"
#include "app.h"

int main(void)
{
    bsp_init();
    app_init();

    for (;;) {
        app_poll();
    }
}
