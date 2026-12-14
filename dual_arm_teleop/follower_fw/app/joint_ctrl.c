#include "joint_ctrl.h"

#include <math.h>

#include "dm_motor.h"

/* ---------- 换算 ---------- */

float jc_joint_to_motor(const joint_cfg_t *cfg, float q_joint)
{
    /* q_motor = dir * ratio * (q_joint - zero_offset) */
    return cfg->direction * cfg->ratio * (q_joint - cfg->zero_offset);
}

float jc_motor_to_joint(const joint_cfg_t *cfg, float q_motor)
{
    /* q_joint = zero_offset + dir * q_motor / ratio */
    return cfg->zero_offset + cfg->direction * q_motor / cfg->ratio;
}

/* ---------- 初始化 ---------- */

void jc_init(joint_ctl_t *j, joint_cfg_t *cfg)
{
    j->cfg = cfg;
    j->target = 0.0f;
    j->target_d = 0.0f;
    j->actual = 0.0f;
    j->vel = 0.0f;
    j->tau = 0.0f;
    j->fb.q = 0.0f;
    j->fb.dq = 0.0f;
    j->fb.tau = 0.0f;
    j->fb.t_mos = 0;
    j->fb.t_rot = 0;
    j->fb.err = 0;
    j->fb.fresh = false;
    j->enabled = false;
    j->clamped = false;
}

/* ---------- 每周期推进 ---------- */

bool jc_step(joint_ctl_t *j, float request, float dt)
{
    if (!isfinite(request)) return j->clamped;

    joint_cfg_t *c = j->cfg;
    bool clamped = false;

    /* 关节限位硬夹 */
    if (request > c->limit_max) {
        request = c->limit_max;
        clamped = true;
    } else if (request < c->limit_min) {
        request = c->limit_min;
        clamped = true;
    }
    j->target_d = request;
    j->clamped = clamped;

    /* 限速：每周期最多走 vmax_joint * dt */
    float step_max = c->vmax_joint * dt;
    if (step_max <= 0.0f) step_max = fabsf(request - j->target);
    float err = request - j->target;
    if (err > step_max)
        j->target += step_max;
    else if (err < -step_max)
        j->target -= step_max;
    else
        j->target = request;

    return clamped;
}

void jc_freeze(joint_ctl_t *j)
{
    j->target = j->actual;
    j->target_d = j->actual;
}

/* ---------- 命令帧 ---------- */

uint32_t jc_build_cmd(const joint_ctl_t *j, uint8_t data[8])
{
    const joint_cfg_t *c = j->cfg;
    float q_motor = jc_joint_to_motor(c, j->target);

    switch (c->mode) {
    case CTRL_POS_VEL: {
        float v_motor = c->vmax_joint * c->ratio * c->posvel_speed_factor;
        dm_build_posvel(q_motor, v_motor, data);
        return dm_posvel_can_id(c->can_id);
    }
    case CTRL_MIT:
        dm_build_mit(q_motor, 0.0f, c->kp, c->kd, 0.0f, c->p_max, c->v_max,
                     c->t_max, data);
        return dm_mit_can_id(c->can_id);
    default:
        return 0;
    }
}

/* ---------- 反馈 ---------- */

void jc_on_feedback(joint_ctl_t *j, const motor_fb_t *fb)
{
    const joint_cfg_t *c = j->cfg;
    j->fb = *fb;
    j->actual = jc_motor_to_joint(c, fb->q);
    j->vel = c->direction * fb->dq / c->ratio;
    j->tau = fb->tau;
}

void jc_apply_zero(joint_ctl_t *j)
{
    /* 电机已把当前输出角记为 0，反馈将从 0 开始。
     * 关节读数连续性：zero_offset' = zero_offset + dir * q_now / ratio */
    joint_cfg_t *c = j->cfg;
    float q_now = j->fb.q;
    c->zero_offset += c->direction * q_now / c->ratio;
    /* 反馈下一帧会从 0 开始，关节读数不变 */
}

void jc_set_offset(joint_ctl_t *j, float offset_rad)
{
    if (isfinite(offset_rad)) j->cfg->zero_offset = offset_rad;
}
