#include "mock_bsp.h"

#include <string.h>

static uint32_t g_ms;
static uint32_t g_ticks;

can_tx_t g_can_tx[1024];
int g_can_tx_count;

uint8_t g_uart_tx[8192];
int g_uart_tx_len;

typedef struct {
    can_frame_t q[64];
    int head, tail;
} can_rxq_t;
static can_rxq_t g_can_rx[3];

static uint8_t g_stream_rx[4096];
static int g_stream_rx_head, g_stream_rx_tail;

static uint8_t g_led_mode;

void mock_reset(void)
{
    g_ms = 0;
    g_ticks = 0;
    g_can_tx_count = 0;
    g_uart_tx_len = 0;
    memset(g_can_rx, 0, sizeof(g_can_rx));
    g_stream_rx_head = g_stream_rx_tail = 0;
    g_led_mode = 0;
}

void mock_set_time(uint32_t ms) { g_ms = ms; }
void mock_advance_time(uint32_t ms)
{
    g_ms += ms;
    g_ticks += ms; /* 1 tick = 1ms */
}
void mock_push_ticks(uint32_t n) { g_ticks += n; }

void mock_can_tx_clear(void) { g_can_tx_count = 0; }
void mock_uart_tx_clear(void) { g_uart_tx_len = 0; }

void mock_can_rx_push(uint8_t bus, uint32_t can_id, const uint8_t data[8])
{
    can_rxq_t *q = &g_can_rx[bus];
    if ((q->tail + 1) % 64 == q->head) return;
    q->q[q->tail].can_id = can_id;
    memcpy(q->q[q->tail].data, data, 8);
    q->tail = (q->tail + 1) % 64;
}

void mock_uart_rx_push(const uint8_t *data, int len)
{
    for (int i = 0; i < len; i++) bsp_stream_rx_push(data[i]);
}

/* ---------------- bsp.h 接口 ---------------- */

void bsp_init(void) {}

uint32_t bsp_millis(void) { return g_ms; }

bool bsp_tick_poll(void)
{
    if (g_ticks == 0) return false;
    g_ticks--;
    return true;
}

void bsp_can_send(uint8_t bus, uint32_t can_id, const uint8_t data[8])
{
    if (g_can_tx_count >= 1024) return;
    g_can_tx[g_can_tx_count].bus = bus;
    g_can_tx[g_can_tx_count].f.can_id = can_id;
    memcpy(g_can_tx[g_can_tx_count].f.data, data, 8);
    g_can_tx_count++;
}

uint16_t bsp_can_pending(uint8_t bus)
{
    can_rxq_t *q = &g_can_rx[bus];
    return (uint16_t)((q->tail - q->head + 64) % 64);
}

bool bsp_can_pop(uint8_t bus, can_frame_t *out)
{
    can_rxq_t *q = &g_can_rx[bus];
    if (q->head == q->tail) return false;
    *out = q->q[q->head];
    q->head = (q->head + 1) % 64;
    return true;
}

/* ---- CAN 诊断（mock：始终健康） ---- */
uint16_t bsp_can_rx_cnt(uint8_t bus) { (void)bus; return 100; }
uint16_t bsp_can_tx_drop(uint8_t bus) { (void)bus; return 0; }
uint32_t bsp_can_esr(uint8_t bus) { (void)bus; return 0; }

/* ---- 统一字节流（mock） ---- */
void bsp_stream_rx_push(uint8_t b)
{
    int next = (g_stream_rx_tail + 1) % 4096;
    if (next == g_stream_rx_head) return;
    g_stream_rx[g_stream_rx_tail] = b;
    g_stream_rx_tail = next;
}

uint16_t bsp_stream_rx_count(void)
{
    return (uint16_t)((g_stream_rx_tail - g_stream_rx_head + 4096) % 4096);
}

uint8_t bsp_stream_rx_read(void)
{
    uint8_t b = g_stream_rx[g_stream_rx_head];
    g_stream_rx_head = (g_stream_rx_head + 1) % 4096;
    return b;
}

bool bsp_stream_tx_write(const uint8_t *data, uint16_t len)
{
    if (g_uart_tx_len + len > 8192) return false;
    memcpy(&g_uart_tx[g_uart_tx_len], data, len);
    g_uart_tx_len += len;
    return true;
}

/* ---- USB CDC（mock：无连接） ---- */
void bsp_usb_poll(void) {}
bool bsp_usb_connected(void) { return false; }
bool bsp_usb_tx(const uint8_t *data, uint16_t len)
{
    (void)data;
    (void)len;
    return false;
}

void bsp_led_set(uint8_t mode) { g_led_mode = mode; }
