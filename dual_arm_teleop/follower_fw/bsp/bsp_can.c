#include "bsp_can.h"

#include "stm32f4xx.h"

#define CAN_RING_SIZE 32

typedef struct {
    can_frame_t buf[CAN_RING_SIZE];
    volatile uint16_t head; /* ISR 写 */
    volatile uint16_t tail; /* 主循环读 */
    uint16_t overflow_cnt;
} can_ring_t;

static can_ring_t g_can1, g_can2;
static uint16_t g_rx_cnt[2];   /* 收到的帧数（饱和） */
static uint16_t g_tx_drop[2];  /* 邮箱等待超时丢弃数 */

static void ring_push(can_ring_t *r, const can_frame_t *f)
{
    uint16_t next = (uint16_t)((r->head + 1) % CAN_RING_SIZE);
    if (next == r->tail) {
        r->overflow_cnt++; /* 丢弃（满） */
        return;
    }
    r->buf[r->head] = *f;
    r->head = next;
}

static void init_one(CAN_TypeDef *can)
{
    can->MCR = CAN_MCR_INRQ;
    while (!(can->MSR & CAN_MSR_INAK)) {
    }
    /* 1Mbps @ APB1 42MHz：BRP=3, TS1=10, TS2=3, SJW=1 → 1+10+3=14tq, 3*14/42M=1us */
    can->BTR = (2U << CAN_BTR_BRP_Pos) | (9U << CAN_BTR_TS1_Pos) |
               (2U << CAN_BTR_TS2_Pos) | (0U << CAN_BTR_SJW_Pos);
    can->MCR = CAN_MCR_ABOM; /* 离开初始化模式 + 自动离线恢复 */
    while (can->MSR & CAN_MSR_INAK) {
    }
}

void bsp_can_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_CAN1EN | RCC_APB1ENR_CAN2EN;

    g_can1.head = g_can1.tail = 0;
    g_can1.overflow_cnt = 0;
    g_can2.head = g_can2.tail = 0;
    g_can2.overflow_cnt = 0;

    init_one(CAN1);
    init_one(CAN2);

    /* ---- 滤波器：共享 28 个 bank，CAN1 用 0-13，CAN2 用 14-27 ----
     * 各 1 个 32bit ID-Mask 滤波器，接受 STDID 0x10-0x1F 到 FIFO0 */
    CAN1->FMR = CAN_FMR_FINIT | (14U << CAN_FMR_CAN2SB_Pos);

    CAN1->FM1R &= ~((1U << 0) | (1U << 14)); /* mask 模式 */
    CAN1->FS1R |= (1U << 0) | (1U << 14);    /* 32bit */
    CAN1->FFA1R &= ~((1U << 0) | (1U << 14)); /* FIFO0 */
    CAN1->sFilterRegister[0].FR1 = (uint32_t)0x10 << 21;
    CAN1->sFilterRegister[0].FR2 = (uint32_t)0x7F0 << 21;
    CAN1->sFilterRegister[14].FR1 = (uint32_t)0x10 << 21;
    CAN1->sFilterRegister[14].FR2 = (uint32_t)0x7F0 << 21;
    CAN1->FA1R |= (1U << 0) | (1U << 14); /* 激活 */

    CAN1->FMR &= ~CAN_FMR_FINIT;

    /* 接收中断 */
    CAN1->IER |= CAN_IER_FMPIE0;
    CAN2->IER |= CAN_IER_FMPIE0;
}

void bsp_can_send(uint8_t bus, uint32_t can_id, const uint8_t data[8])
{
    CAN_TypeDef *can = (bus == CAN_BUS_1) ? CAN1 : CAN2;

    /* bxCAN 只有 3 个发送邮箱；CAN1 上每拍要发 4 帧（j0-j3），
     * 邮箱全忙时若直接丢弃，第 4 帧（j3）会被系统性饿死 →
     * 电机通信丢失自保护失能。此处有界等待邮箱空闲（1Mbps 下
     * 单帧约 130us，1ms 上限内足以腾出邮箱）。 */
    uint32_t mbox = 0;
    uint32_t spin = 0;
    for (;;) {
        uint32_t tme = can->TSR & (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2);
        if (tme & CAN_TSR_TME0) {
            mbox = 0;
            break;
        } else if (tme & CAN_TSR_TME1) {
            mbox = 1;
            break;
        } else if (tme & CAN_TSR_TME2) {
            mbox = 2;
            break;
        }
        if (++spin > 200000u) { /* ~1ms 仍无空闲邮箱（总线异常），丢弃 */
            uint8_t idx = (can == CAN2) ? 1U : 0U;
            if (g_tx_drop[idx] < 0xFFFFu) g_tx_drop[idx]++;
            return;
        }
    }

    can->sTxMailBox[mbox].TDTR = 8U;
    /* bxCAN 数据寄存器为小端：Data0 在 [7:0]，Data3 在 [31:24]
     * （实机抓帧验证：2026-12-13 从臂 j4 反馈解码） */
    can->sTxMailBox[mbox].TDLR = ((uint32_t)data[3] << 24) |
                                 ((uint32_t)data[2] << 16) |
                                 ((uint32_t)data[1] << 8) | data[0];
    can->sTxMailBox[mbox].TDHR = ((uint32_t)data[7] << 24) |
                                 ((uint32_t)data[6] << 16) |
                                 ((uint32_t)data[5] << 8) | data[4];
    can->sTxMailBox[mbox].TIR = (can_id << 21) | CAN_TI0R_TXRQ;
}

static void rx0_isr(CAN_TypeDef *can, can_ring_t *r)
{
    while (can->RF0R & CAN_RF0R_FMP0) {
        can_frame_t f;
        f.can_id = can->sFIFOMailBox[0].RIR >> 21;
        uint32_t dlr = can->sFIFOMailBox[0].RDLR;
        uint32_t dhr = can->sFIFOMailBox[0].RDHR;
        /* 小端：Data0 在 [7:0] */
        f.data[0] = (uint8_t)(dlr & 0xFF);
        f.data[1] = (uint8_t)((dlr >> 8) & 0xFF);
        f.data[2] = (uint8_t)((dlr >> 16) & 0xFF);
        f.data[3] = (uint8_t)((dlr >> 24) & 0xFF);
        f.data[4] = (uint8_t)(dhr & 0xFF);
        f.data[5] = (uint8_t)((dhr >> 8) & 0xFF);
        f.data[6] = (uint8_t)((dhr >> 16) & 0xFF);
        f.data[7] = (uint8_t)((dhr >> 24) & 0xFF);
        ring_push(r, &f);
        {
            uint8_t idx = (can == CAN2) ? 1U : 0U;
            if (g_rx_cnt[idx] < 0xFFFFu) g_rx_cnt[idx]++;
        }
        can->RF0R |= CAN_RF0R_RFOM0;
    }
}

void bsp_can1_rx0_isr(void) { rx0_isr(CAN1, &g_can1); }
void bsp_can2_rx0_isr(void) { rx0_isr(CAN2, &g_can2); }

uint16_t bsp_can_rx_cnt(uint8_t bus)
{
    return g_rx_cnt[(bus == CAN_BUS_2) ? 1U : 0U];
}

uint16_t bsp_can_tx_drop(uint8_t bus)
{
    return g_tx_drop[(bus == CAN_BUS_2) ? 1U : 0U];
}

uint32_t bsp_can_esr(uint8_t bus)
{
    CAN_TypeDef *can = (bus == CAN_BUS_2) ? CAN2 : CAN1;
    return can->ESR;
}

uint16_t bsp_can_pending(uint8_t bus)
{
    can_ring_t *r = (bus == CAN_BUS_1) ? &g_can1 : &g_can2;
    return (uint16_t)((r->head - r->tail) % CAN_RING_SIZE);
}

bool bsp_can_pop(uint8_t bus, can_frame_t *out)
{
    can_ring_t *r = (bus == CAN_BUS_1) ? &g_can1 : &g_can2;
    if (r->head == r->tail) return false;
    *out = r->buf[r->tail];
    r->tail = (uint16_t)((r->tail + 1) % CAN_RING_SIZE);
    return true;
}
