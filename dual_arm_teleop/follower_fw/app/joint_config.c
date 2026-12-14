/*
 * 从臂 7 关节配置表 —— ★ 实机标定必改文件 ★
 *
 * 已按现有资料填好默认值：
 *  - 电机型号/内置减速比：达妙官方规格（DM4340P=40:1, DM8009P=9:1, DM4310=10:1）
 *    内置减速在电机固件内部处理，MIT/位置模式的 p_des 与反馈 POS 均为减速器
 *    输出端角度，故下表 ratio 只填「电机输出 → 关节」的外部传动比。
 *  - 外部传动 ratio：从 congbi_urdf 的 SW 导出 CSV 推断（j0 50T/25T=2:1、
 *    j2 40T/20T=2:1、j3 20T/20T=1:1；j1=DM8009P 直连，RAU5005 为交叉滚子
 *    轴承型号；j4-j6 待确认，默认 1:1）
 *  - direction / zero_offset：无法从 URDF 推断，默认 +1 / 0，★ 必须实测标定 ★
 *  - CAN ID：全臂统一编号 j0-j6 = 1-7（CAN1: 1-4，CAN2: 5-7），反馈 ID=0x10+ID
 *  - P/V/T_MAX：达妙电机出厂默认（与 openarm_can 库一致），★ 必须与达妙
 *    上位机中每台电机的设置一致 ★
 *
 * 标定方法：逐关节 ENABLE 后微动目标角度，观察反馈与实际转向是否一致来确定
 * direction；用 CMD_SET_ZERO 标 zero_offset（见 docs/01）。
 */
#include "joint_config.h"

const joint_cfg_t g_joint_cfg[NUM_JOINTS] = {
    /* name,  motor,      bus, id, fbid,  mode,         p_max, v_max, t_max,
       ratio, dir,  zero,  lim-,    lim+,    vmax_j, posvel_f, kp,   kd  */
    {"j0", MOTOR_DM4340, 1, 1, 0x11, CTRL_POS_VEL, 12.5f, 10.0f, 28.0f,
     2.0f, 1.0f, 0.0f, -3.1415927f, 3.1415927f, 3.0f, 1.0f, 60.0f, 1.5f},
    {"j1", MOTOR_DM8009, 1, 2, 0x12, CTRL_POS_VEL, 12.5f, 45.0f, 54.0f,
     1.0f, 1.0f, 0.0f, -3.1415927f, 3.1415927f, 3.0f, 1.0f, 80.0f, 2.0f},
    {"j2", MOTOR_DM4340, 1, 3, 0x13, CTRL_POS_VEL, 12.5f, 10.0f, 28.0f,
     2.0f, 1.0f, 0.0f, -3.1415927f, 3.1415927f, 2.5f, 1.0f, 40.0f, 1.0f},
    {"j3", MOTOR_DM4340, 1, 4, 0x14, CTRL_POS_VEL, 12.5f, 10.0f, 28.0f,
     1.0f, 1.0f, 0.0f, -3.1415927f, 3.1415927f, 2.5f, 1.0f, 30.0f, 0.8f},
    {"j4", MOTOR_DM4340, 2, 5, 0x15, CTRL_POS_VEL, 12.5f, 10.0f, 28.0f,
     1.0f, 1.0f, 0.0f, -3.1415927f, 3.1415927f, 2.5f, 1.0f, 30.0f, 0.8f},
    {"j5", MOTOR_DM4310, 2, 6, 0x16, CTRL_POS_VEL, 12.5f, 30.0f, 10.0f,
     1.0f, 1.0f, 0.0f, -3.1415927f, 3.1415927f, 2.0f, 1.0f, 20.0f, 0.5f},
    {"j6", MOTOR_DM4310, 2, 7, 0x17, CTRL_POS_VEL, 12.5f, 30.0f, 10.0f,
     1.0f, 1.0f, 0.0f, -3.1415927f, 3.1415927f, 1.5f, 1.0f, 15.0f, 0.4f},
};
