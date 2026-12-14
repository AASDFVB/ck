#include "dm_motor.h"

#include <math.h>
#include <string.h>

/* ---------- CAN ID ---------- */

uint32_t dm_posvel_can_id(uint8_t can_id) { return 0x100u + can_id; }
uint32_t dm_mit_can_id(uint8_t can_id) { return can_id; }
uint32_t dm_feedback_can_id(uint8_t can_id) { return 0x10u + can_id; }

/* ---------- 命令帧 ---------- */

uint8_t dm_build_enable(uint8_t data[8])
{
    memset(data, 0xFF, 8);
    data[7] = 0xFC;
    return 8;
}

uint8_t dm_build_disable(uint8_t data[8])
{
    memset(data, 0xFF, 8);
    data[7] = 0xFD;
    return 8;
}

uint8_t dm_build_zero(uint8_t data[8])
{
    memset(data, 0xFF, 8);
    data[7] = 0xFE;
    return 8;
}

/* 位置控制模式：float32 小端（M4/x86 均 LE，直接 memcpy） */
uint8_t dm_build_posvel(float p_out, float v_out, uint8_t data[8])
{
    float v = fabsf(v_out);
    if (v < 0.05f) v = 0.05f; /* v_des 地板值，避免梯形轨迹卡死 */
    memcpy(&data[0], &p_out, 4);
    memcpy(&data[4], &v, 4);
    return 8;
}

/* ---------- 缩放 ---------- */

uint16_t dm_scale_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    if (x < x_min) x = x_min;
    if (x > x_max) x = x_max;
    float span = x_max - x_min;
    float norm = (x - x_min) / span; /* [0,1] */
    uint32_t maxv = ((uint32_t)1u << bits) - 1u;
    return (uint16_t)(norm * (float)maxv + 0.5f);
}

float dm_scale_from_uint(uint16_t u, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    uint32_t maxv = ((uint32_t)1u << bits) - 1u;
    return ((float)u / (float)maxv) * span + x_min;
}

/* ---------- MIT 编帧 ----------

 * 帧布局（达妙手册 / openarm_can）：
 *   D0 D1 : p_des[15:8] p_des[7:0]
 *   D2 D3 : v_des[11:4] | v_des[3:0] Kp[11:8]
 *   D4    : Kp[7:0]
 *   D5 D6 : Kd[11:4] | Kd[3:0] t_ff[11:8]
 *   D7    : t_ff[7:0]
 */
uint8_t dm_build_mit(float p, float v, float kp, float kd, float tau,
                     float p_max, float v_max, float t_max, uint8_t data[8])
{
    uint16_t p_u = dm_scale_to_uint(p, -p_max, p_max, 16);
    uint16_t v_u = dm_scale_to_uint(v, -v_max, v_max, 12);
    uint16_t kp_u = dm_scale_to_uint(kp, 0.0f, 500.0f, 12);
    uint16_t kd_u = dm_scale_to_uint(kd, 0.0f, 5.0f, 12);
    uint16_t t_u = dm_scale_to_uint(tau, -t_max, t_max, 12);

    data[0] = (uint8_t)(p_u >> 8);
    data[1] = (uint8_t)(p_u & 0xFF);
    data[2] = (uint8_t)(v_u >> 4);
    data[3] = (uint8_t)(((v_u & 0xF) << 4) | ((kp_u >> 8) & 0xF));
    data[4] = (uint8_t)(kp_u & 0xFF);
    data[5] = (uint8_t)(kd_u >> 4);
    data[6] = (uint8_t)(((kd_u & 0xF) << 4) | ((t_u >> 8) & 0xF));
    data[7] = (uint8_t)(t_u & 0xFF);
    return 8;
}

/* ---------- 反馈解码 ---------- */
bool dm_parse_feedback(const uint8_t data[8], float p_max, float v_max,
                       float t_max, motor_fb_t *out)
{
    if (out == NULL) return false;

    out->err = data[0] >> 4; /* 高 4 位状态/故障码 */
    uint16_t p_u = ((uint16_t)data[1] << 8) | data[2];
    uint16_t v_u = ((uint16_t)data[3] << 4) | ((uint16_t)data[4] >> 4);
    uint16_t t_u = ((uint16_t)(data[4] & 0xF) << 8) | data[5];

    out->q = dm_scale_from_uint(p_u, -p_max, p_max, 16);
    out->dq = dm_scale_from_uint(v_u, -v_max, v_max, 12);
    out->tau = dm_scale_from_uint(t_u, -t_max, t_max, 12);
    out->t_mos = (int8_t)data[6];
    out->t_rot = (int8_t)data[7];
    out->fresh = true;
    return true;
}
