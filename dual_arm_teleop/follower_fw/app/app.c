/*
 * 应用核心实现。
 *
 * 控制节拍 1 kHz：对每个已使能关节限速推进目标并发送达妙位置控制帧；
 * STOPPED 时目标冻结为当前实际位置（保持力矩，防坠落）；
 * DISABLED 时电机静默。
 *
 * 反馈：CAN RX 帧按反馈 ID（0x10+电机ID）路由到关节，换算回关节空间；
 * 任一电机 ERR>=8 或反馈超时 → 联锁 STOPPED。
 */
#include "app.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../bsp/bsp.h"
#include "app_types.h"
#include "dm_motor.h"
#include "joint_config.h"
#include "joint_ctrl.h"
#include "safety.h"
#include "serial_protocol.h"

#define FW_VERSION_STR "dual_arm_follower v0.1 (C-board, POS-VEL default)"
#define CONTROL_DT 0.002f /* 500 Hz（CAN1 四电机总线负载 94%→47%） */

#define STATUS_PERIOD_MS 10u
#define STATUS_PAYLOAD_LEN 96u
/* 载荷布局：0 state | 1 stop_reason | 2 flags | 3..65 关节×7(9B) |
 * 66..79 各关节反馈年龄 u16 ms×7 | 80..87 CAN1 {rx,txdrop,esr} |
 * 88..95 CAN2 同 */

/* ---------------- 全局对象 ---------------- */

static joint_cfg_t g_cfg_ram[NUM_JOINTS]; /* 配置 RAM 副本（offset 可运行期修改） */
static joint_ctl_t g_joints[NUM_JOINTS];
static safety_t g_safety;
static sp_parser_t g_parser;

static uint32_t g_last_fb_ms[NUM_JOINTS];
static uint32_t g_enable_ms[NUM_JOINTS];
static uint8_t g_last_seq;
static uint32_t g_last_status_ms;
static uint32_t g_status_dropped;
static bool g_frozen; /* STOPPED 冻结已执行 */
static uint8_t g_tick_phase; /* 1kHz tick 的二分相（控制节拍 500Hz） */
static uint8_t g_enable_retry[NUM_JOINTS]; /* FC 重试计数 */

#define ENABLE_GRACE_MS 100u /* 使能后宽限期：忽略电机 err==0 的过渡帧 */
#define PROBE_TIMEOUT_MS 120u /* 使能探测：零力矩帧诱导反馈的最长等待 */

/* 使能探测状态机：达妙电机只在收到命令时回复反馈，
 * 而 ENABLE 又要求"有反馈才能锚定"——所以失能状态下先发零力矩探测帧
 * 诱导反馈，收集齐后再真正使能。 */
static bool g_probing;
static uint32_t g_probe_deadline_ms;
static uint8_t g_probe_mask;
static uint8_t g_pending_cmd, g_pending_seq, g_pending_code;
static bool g_pending_is_nack;

/* ---------------- 内部函数 ---------------- */

static void send_ack(uint8_t cmd, uint8_t seq, uint8_t code, bool nack)
{
    uint8_t buf[SP_FRAME_OVERHEAD + 2];
    uint8_t payload[2] = {cmd, code};
    uint8_t rc = nack ? RSP_NACK : RSP_ACK;
    size_t n = sp_build(buf, rc, seq, payload, 2);
    bsp_stream_tx_write(buf, (uint16_t)n);
}

static void send_info(const char *msg)
{
    uint8_t buf[SP_FRAME_OVERHEAD + 64];
    size_t len = strlen(msg);
    if (len > 64) len = 64;
    size_t n = sp_build(buf, RSP_INFO, 0, (const uint8_t *)msg, (uint8_t)len);
    bsp_stream_tx_write(buf, (uint16_t)n);
}

/* 使能指定关节（已校验反馈新鲜）：进入软启动队列，
 * 每个控制节拍实际使能 1 个关节（避免多电机同时上电的电流冲击） */
static uint8_t g_enable_queue; /* 待使能关节位掩码 */

static void enable_joints(uint8_t mask)
{
    g_enable_queue |= mask;
}

/* 每个控制节拍调用：从队列取 1 个关节发 FC 并锚定 */
static void enable_queue_tick(void)
{
    if (g_enable_queue == 0) return;
    uint8_t data[8];
    int i;
    for (i = 0; i < NUM_JOINTS; i++) {
        if (g_enable_queue & (1u << i)) break;
    }
    if (i >= NUM_JOINTS) return;
    if (!g_joints[i].enabled) {
        g_joints[i].target = g_joints[i].actual; /* 锚定，无跳变 */
        g_joints[i].target_d = g_joints[i].actual;
        dm_build_enable(data);
        bsp_can_send(g_joints[i].cfg->can_bus,
                     dm_mit_can_id(g_joints[i].cfg->can_id), data);
        g_joints[i].enabled = true;
        g_enable_ms[i] = bsp_millis();
        g_enable_retry[i] = 0;
        safety_on_enable(&g_safety, 1u << i);
    }
    g_enable_queue &= (uint8_t)~(1u << i);
}

static void disable_joints(uint8_t mask)
{
    g_enable_queue &= (uint8_t)~mask; /* 取消待使能 */
    uint8_t data[8];
    dm_build_disable(data);
    for (int i = 0; i < NUM_JOINTS; i++) {
        if (!(mask & (1u << i))) continue;
        if (!g_joints[i].enabled) continue;
        bsp_can_send(g_joints[i].cfg->can_bus, dm_mit_can_id(g_joints[i].cfg->can_id), data);
        g_joints[i].enabled = false;
    }
}

static void freeze_all(void)
{
    for (int i = 0; i < NUM_JOINTS; i++) {
        if (g_joints[i].enabled) jc_freeze(&g_joints[i]);
    }
    g_frozen = true;
}

/* ---------------- 命令处理 ---------------- */

static void handle_frame(void)
{
    uint8_t cmd = sp_frame_cmd(&g_parser);
    uint8_t seq = sp_frame_seq(&g_parser);
    uint8_t len = sp_frame_len(&g_parser);
    const uint8_t *p = sp_frame_payload(&g_parser);

    uint32_t now = bsp_millis();
    safety_mark_frame(&g_safety, now);
    g_last_seq = seq;

    /* STOPPED 锁存期间只接受 复位/急停/查询/失能 */
    if (g_safety.state == ARM_STOPPED && cmd != CMD_RESET_STOP &&
        cmd != CMD_ESTOP && cmd != CMD_GET_STATUS && cmd != CMD_DISABLE) {
        send_ack(cmd, seq, SP_ERR_STATE, true);
        return;
    }

    switch (cmd) {
    case CMD_SET_TARGET: {
        if (len != 1 + NUM_JOINTS * 4) {
            send_ack(cmd, seq, SP_ERR_BAD_LEN, true);
            return;
        }
        uint8_t flags = p[0];
        float q[NUM_JOINTS];
        for (int i = 0; i < NUM_JOINTS; i++) {
            q[i] = sp_get_f32(&p[1 + i * 4]);
            if (!isfinite(q[i])) {
                send_ack(cmd, seq, SP_ERR_BAD_PAYLOAD, true);
                return;
            }
        }
        if (!safety_armed(&g_safety)) {
            send_ack(cmd, seq, SP_ERR_STATE, true);
            return;
        }
        safety_mark_target(&g_safety, now);
        bool any_clamped = false;
        for (int i = 0; i < NUM_JOINTS; i++) {
            if (!g_joints[i].enabled) continue;
            if (flags & 0x01) {
                /* 跳变直取（PC 侧已确认安全） */
                float t = q[i];
                if (t > g_joints[i].cfg->limit_max) t = g_joints[i].cfg->limit_max;
                if (t < g_joints[i].cfg->limit_min) t = g_joints[i].cfg->limit_min;
                g_joints[i].target = t;
                g_joints[i].target_d = t;
            } else {
                any_clamped |= jc_step(&g_joints[i], q[i], CONTROL_DT);
            }
        }
        if (any_clamped) safety_on_clamped(&g_safety);
        if (g_safety.state == ARM_HOLD && g_safety.enabled_mask != 0)
            g_safety.state = ARM_TRACKING;
        send_ack(cmd, seq, SP_OK, false);
        break;
    }

    case CMD_ENABLE: {
        if (len != 1) {
            send_ack(cmd, seq, SP_ERR_BAD_LEN, true);
            return;
        }
        uint8_t mask = p[0] & 0x7F;
        bool all_fresh = true;
        for (int i = 0; i < NUM_JOINTS; i++) {
            if ((mask & (1u << i)) && !g_joints[i].fb.fresh) all_fresh = false;
        }
        if (all_fresh) {
            /* 已有反馈：直接锚定使能 */
            enable_joints(mask);
            send_ack(cmd, seq, SP_OK, false);
            return;
        }
        /* 无反馈：启动零力矩探测，ACK 延后（探测完成后发送） */
        g_probing = true;
        g_probe_mask = mask;
        g_probe_deadline_ms = bsp_millis() + PROBE_TIMEOUT_MS;
        g_pending_cmd = cmd;
        g_pending_seq = seq;
        g_pending_code = SP_OK;
        g_pending_is_nack = false;
        break;
    }

    case CMD_DISABLE: {
        if (len != 1) {
            send_ack(cmd, seq, SP_ERR_BAD_LEN, true);
            return;
        }
        uint8_t mask = p[0] & 0x7F;
        disable_joints(mask);
        safety_on_disable(&g_safety, mask);
        send_ack(cmd, seq, SP_OK, false);
        break;
    }

    case CMD_SET_GAINS: {
        if (len != NUM_JOINTS * 8) {
            send_ack(cmd, seq, SP_ERR_BAD_LEN, true);
            return;
        }
        for (int i = 0; i < NUM_JOINTS; i++) {
            float kp = sp_get_f32(&p[i * 8]);
            float kd = sp_get_f32(&p[i * 8 + 4]);
            if (!isfinite(kp) || !isfinite(kd) || kp < 0 || kd <= 0) {
                send_ack(cmd, seq, SP_ERR_BAD_PAYLOAD, true);
                return;
            }
            g_cfg_ram[i].kp = kp;
            g_cfg_ram[i].kd = kd;
        }
        send_ack(cmd, seq, SP_OK, false);
        break;
    }

    case CMD_SET_ZERO: {
        if (len != 1) {
            send_ack(cmd, seq, SP_ERR_BAD_LEN, true);
            return;
        }
        uint8_t mask = p[0] & 0x7F;
        uint8_t data[8];
        dm_build_zero(data);
        for (int i = 0; i < NUM_JOINTS; i++) {
            if (!(mask & (1u << i))) continue;
            if (!g_joints[i].fb.fresh) {
                send_ack(cmd, seq, SP_ERR_BAD_PAYLOAD, true);
                return;
            }
            /* 先同步 offset（基于回零前的反馈），再发 FE */
            jc_apply_zero(&g_joints[i]);
            bsp_can_send(g_joints[i].cfg->can_bus,
                         dm_mit_can_id(g_joints[i].cfg->can_id), data);
        }
        send_ack(cmd, seq, SP_OK, false);
        break;
    }

    case CMD_SET_OFFSETS: {
        if (len != NUM_JOINTS * 4) {
            send_ack(cmd, seq, SP_ERR_BAD_LEN, true);
            return;
        }
        for (int i = 0; i < NUM_JOINTS; i++) {
            float off = sp_get_f32(&p[i * 4]);
            if (!isfinite(off)) {
                send_ack(cmd, seq, SP_ERR_BAD_PAYLOAD, true);
                return;
            }
            /* 零位重定义：目标随偏移平移，下一帧电机指令保持同一物理位置
             * （p_des = ratio·dir·(target−offset) 不变），无跳变、无回退 */
            float delta = off - g_joints[i].cfg->zero_offset;
            jc_set_offset(&g_joints[i], off);
            g_joints[i].target += delta;
            g_joints[i].target_d += delta;
        }
        send_ack(cmd, seq, SP_OK, false);
        break;
    }

    case CMD_ESTOP:
        safety_on_estop(&g_safety);
        freeze_all();
        send_ack(cmd, seq, SP_OK, false);
        break;

    case CMD_RESET_STOP:
        safety_on_reset_stop(&g_safety);
        g_frozen = false;
        send_ack(cmd, seq, SP_OK, false);
        break;

    case CMD_GET_STATUS:
        send_ack(cmd, seq, SP_OK, false); /* 状态帧紧跟其后由主循环发出 */
        break;

    default:
        send_ack(cmd, seq, SP_ERR_UNKNOWN_CMD, true);
        break;
    }
}

/* ---------------- 使能探测 ---------------- */

static void send_probe_frames(void)
{
    /* 零力矩 MIT 探测帧（kp=kd=0, pos=vel=tau=0）：失能电机收到后回复反馈，
     * 不产生任何力矩 */
    uint8_t data[8];
    for (int i = 0; i < NUM_JOINTS; i++) {
        if (!(g_probe_mask & (1u << i))) continue;
        const joint_cfg_t *c = g_joints[i].cfg;
        dm_build_mit(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, c->p_max, c->v_max,
                     c->t_max, data);
        bsp_can_send(c->can_bus, dm_mit_can_id(c->can_id), data);
    }
}

static void probe_tick(uint32_t now_ms)
{
    if (!g_probing) return;
    if (now_ms < g_probe_deadline_ms) {
        send_probe_frames();
        return;
    }
    /* 探测结束：检查反馈 */
    bool all_fresh = true;
    for (int i = 0; i < NUM_JOINTS; i++) {
        if ((g_probe_mask & (1u << i)) && !g_joints[i].fb.fresh) all_fresh = false;
    }
    g_probing = false;
    if (all_fresh) {
        enable_joints(g_probe_mask);
        send_ack(g_pending_cmd, g_pending_seq, SP_OK, false);
    } else {
        g_pending_code = SP_ERR_BAD_PAYLOAD; /* 探测超时：部分电机无反馈 */
        g_pending_is_nack = true;
        send_ack(g_pending_cmd, g_pending_seq, SP_ERR_BAD_PAYLOAD, true);
    }
}

/* ---------------- 控制节拍（1 kHz） ---------------- */

static void control_step(uint32_t now_ms)
{
    bool silent = safety_tick(&g_safety, now_ms);
    if (silent) return;

    /* STOPPED：冻结一次目标，之后持续以当前位发帧（保持力矩） */
    if (g_safety.state == ARM_STOPPED && !g_frozen) freeze_all();

    /* 电机故障检测：反馈超时 / ERR>=8 / 使能后意外失能（宽限期外 err==0）。
     * 意外失能先重发 FC 重试（FC 单帧偶发丢失），3 次仍失能才判故障 */
    for (int i = 0; i < NUM_JOINTS; i++) {
        if (!g_joints[i].enabled) continue;
        bool fb_timeout = (now_ms - g_last_fb_ms[i]) > WDT_FEEDBACK_MS;
        bool unexpected_off = g_joints[i].fb.err == 0 &&
                              (now_ms - g_enable_ms[i]) > ENABLE_GRACE_MS;
        if (unexpected_off && g_enable_retry[i] < 3) {
            uint8_t data[8];
            dm_build_enable(data);
            bsp_can_send(g_joints[i].cfg->can_bus,
                         dm_mit_can_id(g_joints[i].cfg->can_id), data);
            g_enable_ms[i] = now_ms; /* 重新计时宽限 */
            g_enable_retry[i]++;
            char msg[48];
            snprintf(msg, sizeof(msg), "FC retry j%d (#%u)", i, g_enable_retry[i]);
            send_info(msg);
            continue;
        }
        if (fb_timeout || g_joints[i].fb.err >= 0x8 || unexpected_off) {
            char msg[96];
            snprintf(msg, sizeof(msg),
                     "MOTOR FAULT j%d timeout=%d err=0x%X unexpected_off=%d age=%lums",
                     i, fb_timeout, g_joints[i].fb.err, unexpected_off,
                     (unsigned long)(now_ms - g_last_fb_ms[i]));
            send_info(msg);
            safety_on_motor_fault(&g_safety);
            if (!g_frozen) freeze_all();
            break;
        }
    }

    /* 发送控制帧 */
    uint8_t data[8];
    for (int i = 0; i < NUM_JOINTS; i++) {
        if (!g_joints[i].enabled) continue;
        uint32_t id = jc_build_cmd(&g_joints[i], data);
        if (id != 0)
            bsp_can_send(g_joints[i].cfg->can_bus, id, data);
    }
}

/* ---------------- 反馈路由 ---------------- */

static void handle_can_frames(void)
{
    can_frame_t f;
    for (uint8_t bus = CAN_BUS_1; bus <= CAN_BUS_2; bus++) {
        while (bsp_can_pending(bus) > 0) {
            if (!bsp_can_pop(bus, &f)) break;
            for (int i = 0; i < NUM_JOINTS; i++) {
                if (g_joints[i].cfg->can_bus != bus) continue;
                if (f.can_id != g_joints[i].cfg->fb_id) continue;
                motor_fb_t fb;
                if (!dm_parse_feedback(f.data, g_joints[i].cfg->p_max,
                                       g_joints[i].cfg->v_max,
                                       g_joints[i].cfg->t_max, &fb))
                    break;
                jc_on_feedback(&g_joints[i], &fb);
                g_last_fb_ms[i] = bsp_millis();
                break;
            }
        }
    }
}

/* ---------------- 状态上报（100 Hz） ---------------- */

static void build_status(uint8_t payload[STATUS_PAYLOAD_LEN])
{
    payload[0] = (uint8_t)g_safety.state;
    payload[1] = (uint8_t)g_safety.stop_reason;
    uint8_t flags = 0;
    if (g_safety.any_motor_fault) flags |= 0x01;
    if (g_safety.any_clamped) flags |= 0x02;
    if (!safety_tracking(&g_safety)) flags |= 0x04; /* 固件限速/保持生效 */
    payload[2] = flags;

    for (int i = 0; i < NUM_JOINTS; i++) {
        uint8_t *o = &payload[3 + i * 9];
        double pos = (double)g_joints[i].actual * 1e6;
        int32_t pos_i = (pos > 2147483000.0) ? 2147483000
                        : (pos < -2147483000.0) ? -2147483000
                                                : (int32_t)pos;
        sp_put_i32(o, pos_i);
        double vel = (double)g_joints[i].vel * 100.0;
        int16_t vel_i = (vel > 32767.0) ? 32767 : (vel < -32768.0) ? -32768 : (int16_t)vel;
        sp_put_i16(&o[4], vel_i);
        double tau = (double)g_joints[i].tau * 100.0;
        int16_t tau_i = (tau > 32767.0) ? 32767 : (tau < -32768.0) ? -32768 : (int16_t)tau;
        sp_put_i16(&o[6], tau_i);
        o[8] = (uint8_t)g_joints[i].fb.t_mos;
    }

    /* 各关节反馈年龄（ms，饱和 u16）：看谁先沉默 */
    for (int i = 0; i < NUM_JOINTS; i++) {
        uint32_t age = bsp_millis() - g_last_fb_ms[i];
        sp_put_u16(&payload[66 + i * 2], age > 65535u ? 65535u : (uint16_t)age);
    }

    /* CAN 总线诊断：每条总线 {rx_cnt u16, tx_drop u16, esr u32} */
    for (int b = 0; b < 2; b++) {
        uint8_t *o = &payload[80 + b * 8];
        uint8_t bus = (b == 0) ? CAN_BUS_1 : CAN_BUS_2;
        sp_put_u16(o, bsp_can_rx_cnt(bus));
        sp_put_u16(&o[2], bsp_can_tx_drop(bus));
        sp_put_u32(&o[4], bsp_can_esr(bus));
    }
}

static void send_status(void)
{
    uint8_t payload[STATUS_PAYLOAD_LEN];
    uint8_t buf[STATUS_PAYLOAD_LEN + SP_FRAME_OVERHEAD];
    build_status(payload);
    size_t n = sp_build(buf, RSP_STATUS, g_last_seq, payload, STATUS_PAYLOAD_LEN);
    if (!bsp_stream_tx_write(buf, (uint16_t)n)) g_status_dropped++;
}

/* ---------------- LED ---------------- */

static void update_led(void)
{
    switch (g_safety.state) {
    case ARM_DISABLED:
        bsp_led_set(LED_ON); /* 待机常亮（上电即有灯） */
        break;
    case ARM_HOLD:
        bsp_led_set(LED_SLOW);
        break;
    case ARM_TRACKING:
        bsp_led_set(LED_FAST);
        break;
    case ARM_STOPPED:
    case ARM_FAULT:
    default:
        bsp_led_set(LED_OFF); /* 急停/故障灭灯 */
        break;
    }
}

/* ---------------- 入口 ---------------- */

void app_init(void)
{
    memcpy(g_cfg_ram, g_joint_cfg, sizeof(g_joint_cfg));
    for (int i = 0; i < NUM_JOINTS; i++) {
        jc_init(&g_joints[i], &g_cfg_ram[i]);
        g_last_fb_ms[i] = 0;
        g_enable_ms[i] = 0;
    }
    safety_init(&g_safety);
    sp_reset(&g_parser);
    g_last_seq = 0;
    g_last_status_ms = 0;
    g_status_dropped = 0;
    g_frozen = false;
    g_probing = false;
    g_probe_mask = 0;
    g_tick_phase = 0;
    send_info(FW_VERSION_STR);
}

void app_poll(void)
{
    /* USB 设备栈任务（OTG 中断由 bsp_isr.c 转发） */
    bsp_usb_poll();

    /* 统一字节流收包（UART1 + USB CDC） */
    while (bsp_stream_rx_count() > 0) {
        uint8_t b = bsp_stream_rx_read();
        if (sp_feed(&g_parser, b)) handle_frame();
    }

    /* 控制节拍：500Hz（每 2 个 1kHz tick 执行一次）
     * 原因：CAN1 上 4 电机 @1kHz 总线占用 ~94%，接近饱和，
     * 反馈帧被低 ID 指令帧挤兑导致电机通信超时自失能；
     * 降频到 500Hz 负载减半，跟随限速 0.5 rad/s 不受影响 */
    bool ticked = bsp_tick_poll();
    if (ticked) {
        enable_queue_tick(); /* 软启动：每 tick 最多使能 1 个关节 */
    }
    if (ticked && ((g_tick_phase ^= 1u) == 0u)) {
        control_step(bsp_millis());
    }

    /* CAN 反馈（先处理，探测完成判定才能看到本轮的反馈） */
    handle_can_frames();

    /* 使能探测状态机（与控制节拍同频 500Hz） */
    if (ticked && g_tick_phase == 0u) {
        probe_tick(bsp_millis());
    }

    /* 100 Hz 状态 */
    uint32_t now = bsp_millis();
    if (now - g_last_status_ms >= STATUS_PERIOD_MS) {
        g_last_status_ms = now;
        send_status();
    }

    update_led();
}
