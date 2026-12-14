/*
 * 安全状态机：使能/跟随/保持/急停冻结 + 三重看门狗 + 电机故障联锁。
 * 纯逻辑模块，无平台依赖（时间由上层注入，便于单元测试）。
 *
 * 状态迁移：
 *   DISABLED --enable--> HOLD --targets--> TRACKING
 *   TRACKING --200ms无目标--> HOLD
 *   任意状态 --ESTOP/通信看门狗/电机故障--> STOPPED（锁存）
 *   STOPPED --reset_stop--> HOLD（或 DISABLED，若未使能任何关节）
 *   DISABLE 全部关节 --> DISABLED
 */
#ifndef SAFETY_H
#define SAFETY_H

#include <stdbool.h>
#include <stdint.h>

#include "app_types.h"

/* 看门狗阈值（毫秒，可调） */
#define WDT_TARGET_MS 200u   /* 无 SET_TARGET → HOLD */
#define WDT_COMM_MS 500u     /* 无任何有效帧 → STOPPED */
#define WDT_FEEDBACK_MS 200u /* 单电机无反馈 → 故障 → STOPPED */

typedef struct {
    arm_state_t state;
    stop_reason_t stop_reason;
    bool any_motor_fault;
    bool any_clamped;
    uint8_t enabled_mask; /* bit i = 关节 i 已使能 */

    /* 内部时间戳 */
    uint32_t last_target_ms;
    uint32_t last_frame_ms;
    bool armed; /* 收到过第一帧后启动看门狗 */
} safety_t;

void safety_init(safety_t *s);

/* 事件注入 */
void safety_mark_target(safety_t *s, uint32_t now_ms); /* 收到 SET_TARGET */
void safety_mark_frame(safety_t *s, uint32_t now_ms);  /* 收到任一有效帧 */
void safety_on_estop(safety_t *s);
void safety_on_reset_stop(safety_t *s);
void safety_on_enable(safety_t *s, uint8_t mask);
void safety_on_disable(safety_t *s, uint8_t mask);
void safety_on_motor_fault(safety_t *s);
void safety_on_clamped(safety_t *s);

/* 周期检查（1 kHz）。返回 true 表示电机应静默（DISABLED 状态不发控制帧） */
bool safety_tick(safety_t *s, uint32_t now_ms);

static inline bool safety_armed(const safety_t *s)
{
    return s->state != ARM_DISABLED;
}
static inline bool safety_tracking(const safety_t *s)
{
    return s->state == ARM_TRACKING;
}

#endif /* SAFETY_H */
