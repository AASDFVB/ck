/*
 * 关节控制器：关节↔电机换算、限位、逐周期限速、生成电机命令帧。
 * 纯逻辑模块，无平台依赖（CAN 发送由上层回调完成）。
 *
 * 配置：g_joint_cfg（ROM 默认表）→ 上层复制为 RAM 副本 →
 * joint_ctl_t.cfg 指向 RAM 副本（SET_ZERO/SET_OFFSETS 可改零位偏移）。
 */
#ifndef JOINT_CTRL_H
#define JOINT_CTRL_H

#include <stdbool.h>
#include <stdint.h>

#include "app_types.h"

typedef struct {
    joint_cfg_t *cfg; /* 指向 RAM 配置副本（非 const，运行期可改 offset） */

    /* 目标侧（关节空间） */
    float target;   /* 限速后的当前指令关节角 */
    float target_d; /* 原始请求目标（未限速） */

    /* 实际侧（关节空间，由反馈换算） */
    float actual;
    float vel;
    float tau; /* 电机输出扭矩（方向未折算，仅监测用） */

    /* 反馈原文（电机输出空间） */
    motor_fb_t fb;

    bool enabled; /* 本关节是否已使能（已发 FC） */
    bool clamped; /* 目标被限位截断 */
} joint_ctl_t;

/* 关节 → 电机输出角 */
float jc_joint_to_motor(const joint_cfg_t *cfg, float q_joint);
/* 电机输出角 → 关节角 */
float jc_motor_to_joint(const joint_cfg_t *cfg, float q_motor);

/* 初始化：目标锚定为当前实际位置（无跳变） */
void jc_init(joint_ctl_t *j, joint_cfg_t *cfg);

/* 每周期推进：限幅 + 限速。dt 秒。返回是否发生 clamp */
bool jc_step(joint_ctl_t *j, float request, float dt);

/* 冻结：目标=当前实际（STOPPED 用） */
void jc_freeze(joint_ctl_t *j);

/* 生成 8 字节电机命令帧；返回 CAN ID；返回 0 表示本周期无需发送 */
uint32_t jc_build_cmd(const joint_ctl_t *j, uint8_t data[8]);

/* 处理一条电机反馈（电机输出空间）；更新关节侧 actual/vel/tau */
void jc_on_feedback(joint_ctl_t *j, const motor_fb_t *fb);

/* SET_ZERO：电机已发 FE（当前输出角记为 0），同步 zero_offset 保持关节读数连续 */
void jc_apply_zero(joint_ctl_t *j);

/* SET_OFFSETS：直接设关节零位偏移（rad） */
void jc_set_offset(joint_ctl_t *j, float offset_rad);

#endif /* JOINT_CTRL_H */
