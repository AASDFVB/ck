/*
 * 从臂 7 关节配置表 —— ★ 实机标定必改文件 ★
 *
 * 默认值来源与标定说明见本文件底部注释与 docs/01_系统总体设计.md。
 * 本头文件只声明；定义在 joint_config.c（ROM 默认表），
 * 上电后 app.c 复制为 RAM 副本（SET_ZERO/SET_OFFSETS 可运行期修改零位）。
 */
#ifndef JOINT_CONFIG_H
#define JOINT_CONFIG_H

#include "app_types.h"

extern const joint_cfg_t g_joint_cfg[NUM_JOINTS];

#endif /* JOINT_CONFIG_H */
