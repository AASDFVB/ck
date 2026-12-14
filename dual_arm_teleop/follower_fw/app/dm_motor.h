/*
 * 达妙 DM 电机 CAN 协议编解码（纯逻辑，无平台依赖）
 * 依据：达妙官方手册 + openarm_can（Apache-2.0）源码，摘要见 docs/03。
 */
#ifndef DM_MOTOR_H
#define DM_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#include "app_types.h"

/* 命令帧 CAN ID 计算 */
uint32_t dm_posvel_can_id(uint8_t can_id);      /* 0x100 + id */
uint32_t dm_mit_can_id(uint8_t can_id);         /* id */
uint32_t dm_feedback_can_id(uint8_t can_id);    /* 0x10 + id */

/* 编帧：返回数据字节数（均为 8） */
uint8_t dm_build_enable(uint8_t data[8]);   /* FF*7, FC */
uint8_t dm_build_disable(uint8_t data[8]);  /* FF*7, FD */
uint8_t dm_build_zero(uint8_t data[8]);     /* FF*7, FE */

/* 位置控制模式（POS-VEL）：p_des/v_des float32 LE */
uint8_t dm_build_posvel(float p_out, float v_out, uint8_t data[8]);

/* MIT 模式：p/v/Kp/Kd/tau 线性缩放，P/V/T_MAX 由电机参数决定 */
uint8_t dm_build_mit(float p, float v, float kp, float kd, float tau,
                     float p_max, float v_max, float t_max, uint8_t data[8]);

/* 反馈解码：data 为 8 字节反馈帧。成功返回 true。 */
bool dm_parse_feedback(const uint8_t data[8], float p_max, float v_max,
                       float t_max, motor_fb_t *out);

/* 缩放工具（暴露给测试） */
uint16_t dm_scale_to_uint(float x, float x_min, float x_max, uint8_t bits);
float dm_scale_from_uint(uint16_t u, float x_min, float x_max, uint8_t bits);

#endif /* DM_MOTOR_H */
