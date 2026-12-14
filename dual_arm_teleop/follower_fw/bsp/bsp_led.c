/*
 * LED 模式输出：0 灭 / 1 常亮 / 2 慢闪(1Hz) / 3 快闪(4Hz)。
 */
#include "bsp.h"

#include "stm32f4xx.h"

/* bsp_gpio.c 实现（bsp.h 已声明） */

void bsp_led_set(uint8_t mode)
{
    uint32_t t = bsp_millis();
    bool on = false;

    switch (mode) {
    case LED_ON:
        on = true;
        break;
    case LED_SLOW:
        on = ((t / 500u) % 2u) == 0;
        break;
    case LED_FAST:
        on = ((t / 125u) % 2u) == 0;
        break;
    default:
        on = false;
        break;
    }
    bsp_led_set_raw(on);
}
