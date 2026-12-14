#include "safety.h"

void safety_init(safety_t *s)
{
    s->state = ARM_DISABLED;
    s->stop_reason = STOP_NONE;
    s->any_motor_fault = false;
    s->any_clamped = false;
    s->enabled_mask = 0;
    s->last_target_ms = 0;
    s->last_frame_ms = 0;
    s->armed = false;
}

void safety_mark_target(safety_t *s, uint32_t now_ms)
{
    s->last_target_ms = now_ms;
    s->armed = true;
}

void safety_mark_frame(safety_t *s, uint32_t now_ms)
{
    s->last_frame_ms = now_ms;
    s->armed = true;
}

void safety_on_estop(safety_t *s)
{
    s->state = ARM_STOPPED;
    s->stop_reason = STOP_ESTOP;
}

void safety_on_reset_stop(safety_t *s)
{
    if (s->state == ARM_STOPPED || s->state == ARM_FAULT) {
        s->state = (s->enabled_mask != 0) ? ARM_HOLD : ARM_DISABLED;
        s->stop_reason = STOP_NONE;
        s->any_motor_fault = false;
    }
}

void safety_on_enable(safety_t *s, uint8_t mask)
{
    s->enabled_mask |= mask;
    if (s->state == ARM_DISABLED) s->state = ARM_HOLD;
}

void safety_on_disable(safety_t *s, uint8_t mask)
{
    s->enabled_mask &= (uint8_t)~mask;
    if (s->enabled_mask == 0 && s->state != ARM_STOPPED &&
        s->state != ARM_FAULT) {
        s->state = ARM_DISABLED;
    }
}

void safety_on_motor_fault(safety_t *s)
{
    s->any_motor_fault = true;
    s->state = ARM_STOPPED;
    s->stop_reason = STOP_MOTOR_FAULT;
}

void safety_on_clamped(safety_t *s) { s->any_clamped = true; }

bool safety_tick(safety_t *s, uint32_t now_ms)
{
    if (!s->armed) {
        s->last_frame_ms = now_ms;
        s->last_target_ms = now_ms;
        return s->state == ARM_DISABLED;
    }

    /* 目标过期：TRACKING → HOLD（保持当前指令，不追陈旧目标） */
    if (s->state == ARM_TRACKING &&
        (now_ms - s->last_target_ms) > WDT_TARGET_MS) {
        s->state = ARM_HOLD;
    }

    /* 通信丢失：有使能关节 → 冻结锁停；无使能关节 → 直接回 DISABLED
     * （开机闲置/失联时无危险，无需每次上电都锁停复位） */
    if (s->state != ARM_STOPPED && s->state != ARM_FAULT &&
        (now_ms - s->last_frame_ms) > WDT_COMM_MS) {
        if (s->enabled_mask == 0) {
            s->state = ARM_DISABLED;
            s->stop_reason = STOP_NONE;
        } else {
            s->state = ARM_STOPPED;
            s->stop_reason = STOP_COMM_WATCHDOG;
        }
    }

    return s->state == ARM_DISABLED;
}
