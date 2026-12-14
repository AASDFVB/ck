/*
 * 主机单元测试：dm_motor / joint_ctrl / serial_protocol / safety /
 * app 集成（mock BSP）。编译运行于 x86，无需硬件与交叉工具链。
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../app/app.h"
#include "../app/app_types.h"
#include "../app/dm_motor.h"
#include "../app/joint_config.h"
#include "../app/joint_ctrl.h"
#include "../app/safety.h"
#include "../app/serial_protocol.h"
#include "mock_bsp.h"

static int g_pass, g_fail;

#define CHECK(cond)                                                       \
    do {                                                                  \
        if (cond) {                                                       \
            g_pass++;                                                     \
        } else {                                                          \
            g_fail++;                                                     \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
        }                                                                 \
    } while (0)

#define CHECK_NEAR(a, b, eps)                                             \
    do {                                                                  \
        double _a = (a), _b = (b);                                        \
        if (fabs(_a - _b) <= (eps)) {                                     \
            g_pass++;                                                     \
        } else {                                                          \
            g_fail++;                                                     \
            printf("FAIL %s:%d: %s=%.6f vs %s=%.6f\n", __FILE__,          \
                   __LINE__, #a, _a, #b, _b);                             \
        }                                                                 \
    } while (0)

static void put_f32_u8(uint8_t *d, float v) { memcpy(d, &v, 4); }
static float get_f32_u8(const uint8_t *d)
{
    float v;
    memcpy(&v, d, 4);
    return v;
}

/* ---------------- dm_motor ---------------- */

static void test_dm_motor(void)
{
    uint8_t d[8];

    /* ID 计算 */
    CHECK(dm_posvel_can_id(3) == 0x103);
    CHECK(dm_mit_can_id(3) == 3);
    CHECK(dm_feedback_can_id(3) == 0x13);

    /* 使能/失能/回零 */
    dm_build_enable(d);
    CHECK(d[7] == 0xFC && d[0] == 0xFF);
    dm_build_disable(d);
    CHECK(d[7] == 0xFD);
    dm_build_zero(d);
    CHECK(d[7] == 0xFE);

    /* POS-VEL：float32 LE */
    dm_build_posvel(1.25f, 0.01f, d);
    CHECK_NEAR(get_f32_u8(&d[0]), 1.25, 1e-6);
    CHECK_NEAR(get_f32_u8(&d[4]), 0.05, 1e-6); /* 速度地板 0.05 */
    dm_build_posvel(0.0f, 6.0f, d);
    CHECK_NEAR(get_f32_u8(&d[4]), 6.0, 1e-6);

    /* MIT：中点 → 缩放中点 */
    dm_build_mit(0.0f, 0.0f, 250.0f, 2.5f, 0.0f, 12.5f, 30.0f, 10.0f, d);
    CHECK(d[0] == 0x80 && d[1] == 0x00); /* p_u=32768 */
    CHECK(d[2] == 0x80);                 /* v_u=2048 高 8 位 */
    CHECK(d[3] == 0x08);                 /* v 低4位=0 | kp 高4位=8 */
    CHECK(d[4] == 0x00);                 /* kp 低 8 位 */
    CHECK(d[5] == 0x80);                 /* kd_u=2048 高 8 位 */
    CHECK(d[6] == 0x08);                 /* kd 低4位=0 | t 高4位=8 */
    CHECK(d[7] == 0x00);                 /* t 低 8 位 */

    /* MIT：端点夹取 */
    dm_build_mit(100.0f, 1000.0f, 1000.0f, 100.0f, 100.0f, 12.5f, 30.0f, 10.0f,
                 d);
    CHECK(d[0] == 0xFF && d[1] == 0xFF); /* p 夹到 65535 */
    CHECK(d[2] == 0xFF && (d[3] >> 4) == 0xF); /* v 夹到 4095 */
    CHECK(d[3] == 0xFF && d[4] == 0xFF);       /* kp 4095 */
    CHECK(d[5] == 0xFF && (d[6] >> 4) == 0xF); /* kd 4095 */
    CHECK(d[6] == 0xFF && d[7] == 0xFF);       /* t 4095 */

    /* 缩放工具往返（x=0 恰为中点） */
    uint16_t u = dm_scale_to_uint(0.0f, -12.5f, 12.5f, 16);
    CHECK(u == 32768);
    CHECK_NEAR(dm_scale_from_uint(u, -12.5f, 12.5f, 16), 0.0, 0.001);

    /* 反馈解码：手工构造帧（id=1, err=1, p=0, v=0, t=0, 40℃, 50℃） */
    uint8_t fb[8] = {0x11, 0x80, 0x00, 0x80, 0x08, 0x00, 40, 50};
    motor_fb_t f;
    CHECK(dm_parse_feedback(fb, 12.5f, 10.0f, 28.0f, &f));
    CHECK(f.err == 0x1);
    CHECK_NEAR(f.q, 0.0, 0.001);
    CHECK_NEAR(f.dq, 0.0, 0.01);
    CHECK_NEAR(f.tau, 0.0, 0.05);
    CHECK(f.t_mos == 40 && f.t_rot == 50);

    /* 反馈端点：POS=0xFFFF → +p_max */
    uint8_t fb2[8] = {0x12, 0xFF, 0xFF, 0x80, 0x08, 0x00, 0, 0};
    CHECK(dm_parse_feedback(fb2, 12.5f, 10.0f, 28.0f, &f));
    CHECK_NEAR(f.q, 12.5, 0.001);
}

/* ---------------- joint_ctrl ---------------- */

static void test_joint_ctrl(void)
{
    joint_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.ratio = 2.0f;
    cfg.direction = 1.0f;
    cfg.zero_offset = 0.0f;
    cfg.limit_min = -3.14f;
    cfg.limit_max = 3.14f;
    cfg.vmax_joint = 3.0f;
    cfg.mode = CTRL_POS_VEL;
    cfg.posvel_speed_factor = 1.0f;
    cfg.can_id = 1;
    cfg.fb_id = 0x11;
    cfg.can_bus = 1;
    cfg.p_max = 12.5f;
    cfg.v_max = 10.0f;
    cfg.t_max = 28.0f;

    CHECK_NEAR(jc_joint_to_motor(&cfg, 1.0f), 2.0f, 1e-6);
    CHECK_NEAR(jc_motor_to_joint(&cfg, 2.0f), 1.0f, 1e-6);

    cfg.direction = -1.0f;
    CHECK_NEAR(jc_joint_to_motor(&cfg, 1.0f), -2.0f, 1e-6);
    cfg.direction = 1.0f;
    cfg.zero_offset = 0.5f;
    CHECK_NEAR(jc_joint_to_motor(&cfg, 1.0f), 1.0f, 1e-6);
    CHECK_NEAR(jc_motor_to_joint(&cfg, 0.0f), 0.5f, 1e-6);
    cfg.zero_offset = 0.0f;

    joint_ctl_t j;
    jc_init(&j, &cfg);

    /* 限位夹取 */
    CHECK(jc_step(&j, 5.0f, 0.001f) == true);
    CHECK_NEAR(j.target_d, 3.14f, 1e-5);

    /* 限速：target=0，请求 1.0，1ms 最多 3*0.001=0.003 */
    j.target = 0.0f;
    jc_step(&j, 1.0f, 0.001f);
    CHECK_NEAR(j.target, 0.003f, 1e-6);

    /* 命令帧：target=0.5 → q_motor=1.0 */
    j.target = 0.5f;
    uint8_t d[8];
    uint32_t id = jc_build_cmd(&j, d);
    CHECK(id == 0x101);
    CHECK_NEAR(get_f32_u8(&d[0]), 1.0f, 1e-6);
    CHECK_NEAR(get_f32_u8(&d[4]), 6.0f, 1e-6); /* v = 3*2*1 */

    /* 反馈换算 */
    motor_fb_t fb = {1.0f, 0.5f, 0.25f, 30, 40, 1, true};
    jc_on_feedback(&j, &fb);
    CHECK_NEAR(j.actual, 0.5f, 1e-6);
    CHECK_NEAR(j.vel, 0.25f, 1e-6);

    /* SET_ZERO 保持关节读数连续 */
    jc_apply_zero(&j); /* fb.q=1.0 → offset += 1*1/2 = 0.5 */
    CHECK_NEAR(j.cfg->zero_offset, 0.5f, 1e-6);
    CHECK_NEAR(jc_motor_to_joint(j.cfg, 0.0f), 0.5f, 1e-6); /* 读数不变 */

    /* 冻结 */
    jc_freeze(&j);
    CHECK_NEAR(j.target, j.actual, 1e-6);

    /* MIT 模式命令帧 */
    j.cfg->mode = CTRL_MIT;
    j.cfg->kp = 200.0f;
    j.cfg->kd = 1.0f;
    j.target = 0.5f;
    id = jc_build_cmd(&j, d);
    CHECK(id == 1);
    CHECK(d[0] == 0x80 && d[1] == 0x00); /* p=0 中点 (target=0.5, offset=0.5 → q_motor=0) */
    /* kp=200 → 200/500*4095=1638=0x666 */
    CHECK((((d[3] & 0xF) << 8) | d[4]) == 0x666);
    /* kd=1.0 → 1/5*4095=819=0x333：高 8 位 0x33 在 d[5]，低 4 位 0x3 在 d[6] 高半字节 */
    CHECK(d[5] == 0x33 && (d[6] >> 4) == 0x3);
    j.cfg->mode = CTRL_POS_VEL;
}

/* ---------------- serial_protocol ---------------- */

static void test_serial(void)
{
    /* 已知向量：CRC16-CCITT-FALSE("123456789") = 0x29B1 */
    CHECK(sp_crc16((const uint8_t *)"123456789", 9) == 0x29B1);

    uint8_t buf[128];
    uint8_t payload[5] = {1, 2, 3, 4, 5};
    size_t n = sp_build(buf, CMD_SET_TARGET, 7, payload, 5);
    CHECK(n == 5 + SP_FRAME_OVERHEAD);

    sp_parser_t p;
    sp_reset(&p);
    bool done = false;
    for (size_t i = 0; i < n; i++) done = sp_feed(&p, buf[i]);
    CHECK(done && sp_frame_cmd(&p) == CMD_SET_TARGET && sp_frame_seq(&p) == 7 &&
          sp_frame_len(&p) == 5);
    CHECK(memcmp(sp_frame_payload(&p), payload, 5) == 0);
    CHECK(p.crc_ok == 1);

    /* 前置噪声重同步（不含 0xAA 的垃圾字节） */
    sp_reset(&p);
    done = false;
    uint8_t noise[3] = {0x00, 0x55, 0x13};
    for (int i = 0; i < 3; i++) sp_feed(&p, noise[i]);
    for (size_t i = 0; i < n; i++) done = sp_feed(&p, buf[i]);
    CHECK(done && sp_frame_cmd(&p) == CMD_SET_TARGET);

    /* 假 SOF（0xAA 在噪声里）：吃掉真帧的 SOF → 该帧必然丢失，
     * 随后第二个完整帧能正常解析（SOF 同步协议的固有行为） */
    sp_reset(&p);
    done = false;
    uint8_t noise2[3] = {0x00, 0xAA, 0x13};
    for (int i = 0; i < 3; i++) sp_feed(&p, noise2[i]);
    for (size_t i = 0; i < n; i++) done = sp_feed(&p, buf[i]);
    CHECK(!done && p.crc_bad >= 1);
    done = false;
    for (size_t i = 0; i < n; i++) done = sp_feed(&p, buf[i]);
    CHECK(done && sp_frame_cmd(&p) == CMD_SET_TARGET);

    /* CRC 错误：丢弃且不报告完成 */
    sp_reset(&p);
    buf[n - 1] ^= 0xFF; /* 破坏 CRC */
    done = false;
    for (size_t i = 0; i < n; i++) done = sp_feed(&p, buf[i]);
    CHECK(!done && p.crc_bad == 1);
    buf[n - 1] ^= 0xFF;

    /* 超长 LEN：溢出丢弃并重同步 */
    sp_reset(&p);
    uint8_t bad[4] = {SP_SOF, CMD_ENABLE, 0, 200};
    for (int i = 0; i < 4; i++) sp_feed(&p, bad[i]);
    CHECK(p.overflow == 1);
    /* 之后仍能同步新帧 */
    done = false;
    for (size_t i = 0; i < n; i++) done = sp_feed(&p, buf[i]);
    CHECK(done);

    /* float/i32/i16 工具往返 */
    uint8_t tmp[8];
    sp_put_f32(tmp, -1.5f);
    CHECK(sp_get_f32(tmp) == -1.5f);
    sp_put_i32(tmp, -1234567);
    CHECK(sp_get_i32(tmp) == -1234567);
    sp_put_i16(tmp, -12345);
    CHECK(sp_get_i16(tmp) == -12345);
}

/* ---------------- safety ---------------- */

static void test_safety(void)
{
    safety_t s;
    safety_init(&s);
    CHECK(s.state == ARM_DISABLED);

    /* 使能 → HOLD */
    safety_on_enable(&s, 0x7F);
    CHECK(s.state == ARM_HOLD && s.enabled_mask == 0x7F);

    /* 目标帧 → TRACKING */
    safety_mark_target(&s, 1000);
    safety_mark_frame(&s, 1000);
    s.state = ARM_TRACKING;
    CHECK(safety_tracking(&s));

    /* 目标看门狗：200ms 无目标 → HOLD */
    CHECK(!safety_tick(&s, 1000 + WDT_TARGET_MS + 1));
    CHECK(s.state == ARM_HOLD);

    /* 通信看门狗：500ms 无帧 → STOPPED */
    CHECK(!safety_tick(&s, 1000 + WDT_COMM_MS + 1));
    CHECK(s.state == ARM_STOPPED && s.stop_reason == STOP_COMM_WATCHDOG);

    /* 锁存：reset 前 ESTOP 保持 STOPPED */
    safety_on_estop(&s);
    CHECK(s.state == ARM_STOPPED && s.stop_reason == STOP_ESTOP);
    safety_on_reset_stop(&s);
    CHECK(s.state == ARM_HOLD);

    /* 电机故障 */
    safety_on_motor_fault(&s);
    CHECK(s.state == ARM_STOPPED && s.stop_reason == STOP_MOTOR_FAULT);
    safety_on_reset_stop(&s);

    /* 全部失能 → DISABLED */
    safety_on_disable(&s, 0x7F);
    CHECK(s.state == ARM_DISABLED);
}

/* ---------------- app 集成 ---------------- */

static void make_fb(uint8_t d[8], uint8_t id, float p, uint8_t err)
{
    uint16_t pu = dm_scale_to_uint(p, -12.5f, 12.5f, 16);
    d[0] = (uint8_t)((id & 0xF) | (err << 4));
    d[1] = (uint8_t)(pu >> 8);
    d[2] = (uint8_t)(pu & 0xFF);
    d[3] = 0x80; /* vel 中点 */
    d[4] = 0x08; /* vel 低4位=0 | tau 高4位=8 */
    d[5] = 0x00; /* tau 中点 */
    d[6] = 30;
    d[7] = 30;
}

static int count_can_id(uint32_t id, uint8_t *last_data)
{
    int n = 0;
    for (int i = 0; i < g_can_tx_count; i++) {
        if (g_can_tx[i].f.can_id == id) {
            n++;
            if (last_data) memcpy(last_data, g_can_tx[i].f.data, 8);
        }
    }
    return n;
}

static bool find_frame(uint8_t cmd, uint8_t *out_code)
{
    int i = 0;
    while (i < g_uart_tx_len) {
        if (g_uart_tx[i] != SP_SOF) {
            i++;
            continue;
        }
        if (i + 5 > g_uart_tx_len) return false;
        uint8_t len = g_uart_tx[i + 3];
        if (i + 5 + len > g_uart_tx_len) return false;
        if (g_uart_tx[i + 1] == cmd) {
            if (out_code && len >= 2) *out_code = g_uart_tx[i + 5];
            return true;
        }
        i += 5 + len;
    }
    return false;
}

/* 取缓冲中最后一个 STATUS 帧（覆盖 5 字节头 + 载荷） */
static bool find_last_status(uint8_t st[128])
{
    int last = -1;
    int i = 0;
    while (i < g_uart_tx_len) {
        if (g_uart_tx[i] != SP_SOF) {
            i++;
            continue;
        }
        if (i + SP_FRAME_OVERHEAD > g_uart_tx_len) return false;
        uint8_t len = g_uart_tx[i + 3];
        if (i + SP_FRAME_OVERHEAD + len > g_uart_tx_len) return false;
        if (g_uart_tx[i + 1] == RSP_STATUS) last = i;
        i += SP_FRAME_OVERHEAD + len;
    }
    if (last < 0) return false;
    uint8_t len = g_uart_tx[last + 3];
    memcpy(st, &g_uart_tx[last], (size_t)len + SP_FRAME_OVERHEAD);
    return true;
}

static void test_app(void)
{
    uint8_t fb[8], d[8], pc[128], payload[64];
    uint8_t code;

    /* 1. 初始化：上电 INFO，状态 DISABLED，不发控制帧 */
    mock_reset();
    app_init();
    CHECK(find_frame(RSP_INFO, NULL));
    mock_can_tx_clear();
    mock_push_ticks(3);
    app_poll();
    CHECK(g_can_tx_count == 0); /* DISABLED 电机静默 */

    /* 2. 注入 7 电机反馈（j0-j3 CAN1 / j4-j6 CAN2） */
    for (int i = 0; i < NUM_JOINTS; i++) {
        make_fb(fb, (uint8_t)(i + 1), 0.0f, 0);
        mock_can_rx_push((i < 4) ? CAN_BUS_1 : CAN_BUS_2, (uint32_t)(0x11 + i),
                         fb);
    }
    mock_push_ticks(1);
    app_poll();

    /* 3. ENABLE 0x7F → ACK + 7 帧 FC（软启动：每 tick 使能 1 个关节） */
    payload[0] = 0x7F;
    size_t n = sp_build(pc, CMD_ENABLE, 1, payload, 1);
    mock_uart_tx_clear();
    mock_uart_rx_push(pc, (int)n);
    mock_push_ticks(1);
    app_poll(); /* ENABLE→队列；同一 tick 已发 j0 的 FC */
    CHECK(find_frame(RSP_ACK, &code) && code == SP_OK);
    for (int t = 0; t < NUM_JOINTS - 1; t++) { /* 再推 6 tick 发齐 j1..j6 */
        mock_push_ticks(1);
        app_poll();
    }
    for (int i = 0; i < NUM_JOINTS; i++) {
        CHECK(count_can_id((uint32_t)(i + 1), d) == 1);
        CHECK(d[7] == 0xFC);
    }

    /* 4. 500Hz 控制帧：位置模式 0x101..0x107，j0 p=0 v=6.0 */
    mock_can_tx_clear();
    mock_push_ticks(2); /* 两个 tick 中必有一个相位 0 → 控制帧 */
    app_poll();
    if (g_can_tx_count != NUM_JOINTS) {
        mock_push_ticks(1);
        app_poll();
    }
    CHECK(g_can_tx_count == NUM_JOINTS);
    for (int i = 0; i < NUM_JOINTS; i++) {
        CHECK(count_can_id((uint32_t)(0x101 + i), d) == 1);
    }
    /* j0：target=0（锚定为反馈 0x8000 的实际值），q_motor=反馈值≈0.000191，
     * v_des=3*2*1=6（16bit 量化：0x8000 → 0.0001907 rad，所有关节的
     * 位置指令都等于该量化后的电机输出反馈值） */
    for (int i = 0; i < g_can_tx_count; i++) {
        if (g_can_tx[i].f.can_id == 0x101 && g_can_tx[i].bus == CAN_BUS_1) {
            CHECK_NEAR(get_f32_u8(&g_can_tx[i].f.data[0]), 0.000191f, 1e-4);
            CHECK_NEAR(get_f32_u8(&g_can_tx[i].f.data[4]), 6.0f, 1e-4);
        }
    }

    /* 5. SET_TARGET：7×0.1 rad → TRACKING，限速推进 */
    payload[0] = 0;
    for (int i = 0; i < NUM_JOINTS; i++) put_f32_u8(&payload[1 + i * 4], 0.1f);
    n = sp_build(pc, CMD_SET_TARGET, 2, payload, 1 + NUM_JOINTS * 4);
    mock_uart_tx_clear();
    mock_uart_rx_push(pc, (int)n);
    mock_push_ticks(1);
    app_poll();
    CHECK(find_frame(RSP_ACK, &code) && code == SP_OK);
    mock_can_tx_clear();
    mock_push_ticks(1);
    app_poll();
    /* j0 一步 = 3.0*0.002 = 0.006 rad 关节角 → q_motor = 0.012 + 锚点偏置 */
    for (int i = 0; i < g_can_tx_count; i++) {
        if (g_can_tx[i].f.can_id == 0x101) {
            CHECK_NEAR(get_f32_u8(&g_can_tx[i].f.data[0]), 0.012191f, 1e-4);
        }
    }

    /* 5b. SET_OFFSETS(+0.5)：电机指令保持连续（p_des 不变），读数平移 */
    mock_can_tx_clear();
    {
        uint8_t offs[28];
        for (int i = 0; i < NUM_JOINTS; i++) put_f32_u8(&offs[i * 4], 0.5f);
        size_t n2 = sp_build(pc, CMD_SET_OFFSETS, 9, offs, 28);
        mock_uart_tx_clear();
        mock_uart_rx_push(pc, (int)n2);
        mock_push_ticks(1);
        app_poll();
        CHECK(find_frame(RSP_ACK, &code) && code == SP_OK);
    }
    mock_can_tx_clear();
    mock_push_ticks(1);
    app_poll();
    for (int i = 0; i < g_can_tx_count; i++) {
        if (g_can_tx[i].f.can_id == 0x101) {
            CHECK_NEAR(get_f32_u8(&g_can_tx[i].f.data[0]), 0.012191f, 1e-4);
        }
    }

    /* 5c. 注入新反馈（err=1 使能）使 actual 按 +0.5 偏移更新 */
    for (int i = 0; i < NUM_JOINTS; i++) {
        make_fb(fb, (uint8_t)(i + 1), 0.0f, 1);
        mock_can_rx_push((i < 4) ? CAN_BUS_1 : CAN_BUS_2, (uint32_t)(0x11 + i), fb);
    }
    mock_push_ticks(1);
    app_poll();

    /* 6. ESTOP → STOPPED，冻结（指令=当前实际≈0.00019），再收 SET_TARGET → NACK */
    mock_uart_tx_clear();
    n = sp_build(pc, CMD_ESTOP, 3, NULL, 0);
    mock_uart_rx_push(pc, (int)n);
    mock_push_ticks(1);
    app_poll();
    CHECK(find_frame(RSP_ACK, &code) && code == SP_OK);
    mock_can_tx_clear();
    mock_push_ticks(1);
    app_poll();
    for (int i = 0; i < g_can_tx_count; i++) {
        if (g_can_tx[i].f.can_id == 0x101) {
            CHECK_NEAR(get_f32_u8(&g_can_tx[i].f.data[0]), 0.000191f, 1e-4);
        }
    }
    mock_uart_tx_clear();
    n = sp_build(pc, CMD_SET_TARGET, 4, payload, 1 + NUM_JOINTS * 4);
    mock_uart_rx_push(pc, (int)n);
    mock_push_ticks(1);
    app_poll();
    CHECK(find_frame(RSP_NACK, &code) && code == SP_ERR_STATE);

    /* 7. RESET_STOP → HOLD；推进时间但持续注入电机反馈（模拟 PC 断连、
     * CAN 正常的真实场景）→ 通信看门狗 → STOPPED(reason=3) */
    n = sp_build(pc, CMD_RESET_STOP, 5, NULL, 0);
    mock_uart_rx_push(pc, (int)n);
    mock_push_ticks(1);
    app_poll();
    for (uint32_t t = 0; t < WDT_COMM_MS + 50; t++) {
        for (int i = 0; i < NUM_JOINTS; i++) {
            make_fb(fb, (uint8_t)(i + 1), 0.0f, 1); /* err=1 使能正常 */
            mock_can_rx_push((i < 4) ? CAN_BUS_1 : CAN_BUS_2,
                             (uint32_t)(0x11 + i), fb);
        }
        mock_advance_time(1);
        app_poll(); /* 每 1ms 处理 1 个节拍 */
    }
    {
        uint8_t st[128];
        CHECK(find_last_status(st));
        CHECK(st[4] == ARM_STOPPED && st[5] == STOP_COMM_WATCHDOG);
    }

    /* 8. 电机故障反馈 → STOPPED(reason=4) */
    n = sp_build(pc, CMD_RESET_STOP, 6, NULL, 0);
    mock_uart_rx_push(pc, (int)n);
    mock_push_ticks(1);
    app_poll();
    make_fb(fb, 1, 0.0f, 0x8); /* j0 过压故障 */
    mock_can_rx_push(CAN_BUS_1, 0x11, fb);
    for (int k = 0; k < 20; k++) {
        mock_advance_time(1);
        app_poll();
    }
    {
        uint8_t st[128];
        CHECK(find_last_status(st));
        CHECK(st[4] == ARM_STOPPED && st[5] == STOP_MOTOR_FAULT);
    }

    /* 9. 全新上电无反馈：ENABLE → 零力矩探测帧 → 注入反馈 → 完成使能
     * （500Hz 节拍：tick1 相位 0→1 不执行，tick2 相位 1→0 执行） */
    mock_reset();
    app_init();
    mock_can_tx_clear();
    mock_uart_tx_clear();
    payload[0] = 0x7F;
    n = sp_build(pc, CMD_ENABLE, 1, payload, 1);
    mock_uart_rx_push(pc, (int)n);
    mock_push_ticks(2);
    app_poll(); /* tick1：处理 ENABLE，探测启动 */
    app_poll(); /* tick2：探测帧发送 */
    CHECK(!find_frame(RSP_ACK, NULL) && !find_frame(RSP_NACK, NULL));
    for (int i = 0; i < NUM_JOINTS; i++) {
        CHECK(count_can_id((uint32_t)(i + 1), d) >= 1);
    }
    CHECK(d[0] == 0x80 && d[7] == 0x00); /* 零力矩 MIT 探测帧特征 */
    /* 注入反馈，推进越过探测超时 */
    for (int i = 0; i < NUM_JOINTS; i++) {
        make_fb(fb, (uint8_t)(i + 1), 0.0f, 0);
        mock_can_rx_push((i < 4) ? CAN_BUS_1 : CAN_BUS_2, (uint32_t)(0x11 + i), fb);
    }
    mock_advance_time(150);
    mock_push_ticks(150);
    mock_uart_tx_clear();
    mock_can_tx_clear();
    app_poll(); /* tick3：相位 0→1，无探测判定 */
    app_poll(); /* tick4：相位 1→0，超时判定 → 完成使能 + ACK */
    CHECK(find_frame(RSP_ACK, &code) && code == SP_OK);
    /* 软启动：FC 每 tick 发 1 帧，推进 7 tick 收齐 */
    mock_can_tx_clear();
    for (int t = 0; t < NUM_JOINTS; t++) {
        mock_push_ticks(1);
        app_poll();
    }
    {
        int fc = 0;
        for (int k = 0; k < g_can_tx_count; k++)
            if (g_can_tx[k].f.data[7] == 0xFC) fc++;
        CHECK(fc == NUM_JOINTS); /* 探测完成后发 7 帧 FC */
    }

    /* 10. 探测超时路径：无反馈 → NACK */
    mock_reset();
    app_init();
    mock_can_tx_clear();
    mock_uart_tx_clear();
    payload[0] = 0x7F;
    n = sp_build(pc, CMD_ENABLE, 1, payload, 1);
    mock_uart_rx_push(pc, (int)n);
    mock_push_ticks(1);
    app_poll(); /* ENABLE 处理 → 探测开始（deadline=now+120ms），tick1 相位 0→1 */
    mock_advance_time(300);
    mock_push_ticks(300);
    mock_uart_tx_clear();
    app_poll(); /* tick2 相位 1→0：超时无反馈 → NACK */
    CHECK(find_frame(RSP_NACK, &code) && code == SP_ERR_BAD_PAYLOAD);
}

int main(void)
{
    printf("== follower_fw host unit tests ==\n");
    test_dm_motor();
    test_joint_ctrl();
    test_serial();
    test_safety();
    test_app();
    printf("PASS %d  FAIL %d\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
