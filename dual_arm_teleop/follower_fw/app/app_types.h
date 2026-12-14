/*
 * dual_arm_teleop follower_fw — 公共类型定义
 * 纯逻辑模块（无 STM32 依赖），可被 host_test 在 x86 上直接编译测试。
 */
#ifndef APP_TYPES_H
#define APP_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#define NUM_JOINTS 7

/* 电机型号（编号与 openarm_can 的 MotorType 一致） */
typedef enum {
    MOTOR_DM4310 = 1,
    MOTOR_DM4340 = 3,
    MOTOR_DM8009 = 7,
} motor_type_t;

/* 控制模式：位置控制（达妙 POS-VEL，本项目从臂默认）/ MIT */
typedef enum {
    CTRL_POS_VEL = 0, /* 0x100+ID, p_des/v_des float32 */
    CTRL_MIT = 1,     /* ID, 16/12bit 混合帧 */
} ctrl_mode_t;

/* 电机反馈（输出端空间） */
typedef struct {
    float q;      /* 输出端位置 rad */
    float dq;     /* 输出端速度 rad/s */
    float tau;    /* 输出端扭矩 Nm */
    int8_t t_mos; /* 驱动器 MOS 温度 ℃ */
    int8_t t_rot; /* 线圈温度 ℃ */
    uint8_t err;  /* 反馈 D[0]>>4：0 失能 / 1 使能 / >=8 故障 */
    bool fresh;   /* 本周期是否收到新反馈 */
} motor_fb_t;

/* 每个关节的完整配置（joint_config.h 中定义整表） */
typedef struct {
    const char *name;          /* "j0".."j6" */
    motor_type_t motor;        /* 电机型号 */
    uint8_t can_bus;           /* 1=CAN1, 2=CAN2 */
    uint8_t can_id;            /* 电机 CAN ID（全臂统一 1..7） */
    uint8_t fb_id;             /* 反馈帧 ID（要求 = 0x10+can_id） */
    ctrl_mode_t mode;          /* 默认 CTRL_POS_VEL（位置控制模式） */

    /* MIT/反馈线性缩放参数 —— 必须与达妙上位机里的 P_MAX/V_MAX/T_MAX 一致 */
    float p_max; /* rad   */
    float v_max; /* rad/s */
    float t_max; /* Nm    */

    /* 关节↔电机换算：q_motor = dir * ratio * (q_joint - zero_offset) */
    float ratio;       /* 电机输出→关节的外部传动比（内置减速已在电机内部处理） */
    float direction;   /* ±1 */
    float zero_offset; /* rad */

    /* 关节限位（rad，URDF） */
    float limit_min;
    float limit_max;

    /* 安全限速：关节空间最大速度 rad/s（固件侧逐周期限步长） */
    float vmax_joint;

    /* 位置控制模式的 v_des 上限（电机输出端 rad/s，固件发 vmax_joint*ratio） */
    float posvel_speed_factor; /* 通常 1.0 */

    /* MIT 模式增益（仅 CTRL_MIT 使用；Kd 必须 >0） */
    float kp;
    float kd;
} joint_cfg_t;

/* 固件运行状态 */
typedef enum {
    ARM_DISABLED = 0,
    ARM_HOLD = 1,
    ARM_TRACKING = 2,
    ARM_STOPPED = 3,
    ARM_FAULT = 4,
} arm_state_t;

typedef enum {
    STOP_NONE = 0,
    STOP_ESTOP = 1,
    STOP_TARGET_WATCHDOG = 2,
    STOP_COMM_WATCHDOG = 3,
    STOP_MOTOR_FAULT = 4,
    STOP_LIMIT = 5,
} stop_reason_t;

extern const joint_cfg_t g_joint_cfg[NUM_JOINTS];

#endif /* APP_TYPES_H */
