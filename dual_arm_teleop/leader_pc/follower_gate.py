"""
FollowerGate：启动对齐 / 每周期限速 / 看门狗 / 锁停。
移植自 openarm-cross-side-teleop 的 FollowerGate 语义（纯 Python，无依赖）。

状态机：
    IDLE ──enable──► ALIGNING ──误差≤tol──► FOLLOWING ◄──（目标新鲜）── HOLDING
    任意 ──estop/越界──► STOPPED（锁存，需 reset）
说明：mark_target() 在每周期 step() 之后调用，step 内用"上一周期标记"判断新鲜度。
"""
import time


class FollowerGate:
    IDLE = 'IDLE'
    ALIGNING = 'ALIGNING'
    FOLLOWING = 'FOLLOWING'
    HOLDING = 'HOLDING'
    STOPPED = 'STOPPED'

    def __init__(self, align_velocity=0.15, align_tolerance=0.03,
                 max_velocity=0.5, max_step=0.005, watchdog_timeout=0.3):
        self.align_velocity = align_velocity
        self.align_tolerance = align_tolerance
        self.max_velocity = max_velocity
        self.max_step = max_step
        self.watchdog_timeout = watchdog_timeout
        self.state = self.IDLE
        self.stop_reason = None
        self.target = [0.0] * 7
        self.last_target_time = 0.0

    # ---- 事件 ----
    def enable(self, current_q):
        """使能：目标锚定当前实际位（无跳变），进入 ALIGNING"""
        if self.state == self.STOPPED:
            return False
        self.target = list(current_q)
        self.state = self.ALIGNING
        self.last_target_time = time.monotonic()
        return True

    def estop(self):
        self.state = self.STOPPED
        self.stop_reason = 'estop'

    def reset_stop(self, current_q):
        if self.state != self.STOPPED:
            return False
        self.target = list(current_q)
        self.state = self.ALIGNING
        self.stop_reason = None
        self.last_target_time = time.monotonic()
        return True

    def disable(self):
        self.state = self.IDLE

    # ---- 每周期（dt 秒） ----
    def step(self, desired_q, actual_q, dt, out_of_range_mask=0):
        """返回 (本周期目标, 状态)。desired_q = map(leader_q)"""
        now = time.monotonic()

        if self.state == self.STOPPED:
            return list(self.target), self.state

        if self.state == self.IDLE:
            self.target = list(actual_q)
            return list(self.target), self.state

        # 越界锁停（参考实现：不 clamp 后继续跟，直接锁存）
        if out_of_range_mask:
            self.state = self.STOPPED
            self.stop_reason = 'leader_out_of_range'
            return list(self.target), self.state

        # 目标新鲜度：过期 → HOLDING（保持不动），恢复新鲜 → FOLLOWING
        stale = (now - self.last_target_time) > self.watchdog_timeout
        if self.state == self.FOLLOWING and stale:
            self.state = self.HOLDING
        elif self.state == self.HOLDING and not stale:
            self.state = self.FOLLOWING
        if self.state == self.HOLDING:
            return list(self.target), self.state

        vmax = self.align_velocity if self.state == self.ALIGNING \
            else self.max_velocity
        step_max = min(self.max_step, vmax * dt)
        for i in range(7):
            err = desired_q[i] - self.target[i]
            err = max(-step_max, min(step_max, err))
            self.target[i] += err

        # 对齐完成判据
        if self.state == self.ALIGNING and \
                max(abs(desired_q[i] - self.target[i]) for i in range(7)) \
                <= self.align_tolerance:
            self.state = self.FOLLOWING

        return list(self.target), self.state

    def mark_target(self):
        self.last_target_time = time.monotonic()
