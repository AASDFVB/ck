#include "bsp_usb.h"

#include "stm32f4xx.h"
#include "tusb.h"

#include "bsp_stream.h"

void bsp_usb_init(void)
{
    /* OTG FS 时钟（AHB2）与引脚 AF10 */
    RCC->AHB2ENR |= RCC_AHB2ENR_OTGFSEN;
    GPIOA->MODER |= (2U << (11 * 2)) | (2U << (12 * 2));
    GPIOA->AFR[1] |= (10U << ((11 - 8) * 4)) | (10U << ((12 - 8) * 4));
    GPIOA->OSPEEDR |= (3U << (11 * 2)) | (3U << (12 * 2));

    NVIC_SetPriority(OTG_FS_IRQn, 2);
    NVIC_EnableIRQ(OTG_FS_IRQn);

    tusb_init();

    /* 大疆 C 板：USB VBUS 未接到 PA9（该脚被 UART1_TX 占用），
     * 硬件 VBUS 检测永远无效 → OTG 核不进入 session、不上拉 D+。
     * RM0090 30.15.2：置 NOVBUSSENS 后 VBUS 视为始终有效（device-only 适用）。 */
    USB_OTG_FS->GCCFG |= USB_OTG_GCCFG_NOVBUSSENS;
}

void bsp_usb_poll(void) { tud_task(); }

bool bsp_usb_connected(void) { return tud_cdc_connected(); }

bool bsp_usb_tx(const uint8_t *data, uint16_t len)
{
    if (!tud_cdc_connected()) return false;
    uint32_t n = tud_cdc_write(data, len);
    tud_cdc_write_flush();
    return n == len;
}

void bsp_usb_irq(void) { tud_int_handler(0); }

/* CDC 接收回调（OTG 中断上下文）：灌入统一字节流 */
void tud_cdc_rx_cb(uint8_t itf)
{
    (void)itf;
    uint8_t buf[64];
    uint32_t n;
    while ((n = tud_cdc_read(buf, sizeof(buf))) > 0) {
        for (uint32_t i = 0; i < n; i++) bsp_stream_rx_push(buf[i]);
    }
}
