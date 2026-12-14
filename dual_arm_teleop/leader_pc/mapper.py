"""
跨侧镜像映射：主臂关节角 → 从臂关节角。

几何契约（参考 openarm-cross-side-teleop）：
    M · T_left(qL) · M == T_right(map(qL)),   M = diag(1,-1,1)
旋转关节下退化为逐关节符号：
    qR,i = s_i · qL,i + o_i
其中 s_i 由两臂关节轴决定：a_R = +M·a_L → s=+1；a_R = −M·a_L → s=−1。

符号表默认值由本项目的 zhubi_urdf / congbi_urdf 轴推导（见 config.yaml）：
    zhubi: j0(0,0,-1) j1(-1,0,0) j2(-1,0,0) j3(1,0,0) j4(0,1,0) j5(-1,0,0) j6(-1,0,0)
    congbi: j0(0,0,1)  j1(1,0,0)  j2(1,0,0)  j3(1,0,0)  j4(0,-1,0) j5(-1,0,0) j6(待确认)
    → signs = [-1, -1, -1, +1, +1, +1, -1(待确认)]
    ★ 从臂 j6 轴 URDF 缺失、主臂零位需实机核对 —— 符号表务必逐关节标定！
"""


class MirrorMapper:
    def __init__(self, signs, offsets, leader_lo=None, leader_hi=None,
                 follower_lo=None, follower_hi=None):
        assert len(signs) == 7 and len(offsets) == 7
        self.signs = list(signs)
        self.offsets = list(offsets)
        self.leader_lo = leader_lo
        self.leader_hi = leader_hi
        self.follower_lo = follower_lo
        self.follower_hi = follower_hi

    def map(self, q_leader):
        """主臂 → 从臂目标。返回 (q_follower, out_of_range_mask)"""
        qf = [0.0] * 7
        oor = 0
        for i in range(7):
            qf[i] = self.signs[i] * q_leader[i] + self.offsets[i]
            if self.follower_lo is not None and self.follower_hi is not None:
                if qf[i] < self.follower_lo[i] - 1e-9 or qf[i] > self.follower_hi[i] + 1e-9:
                    oor |= (1 << i)
                    # 硬夹（上报越界但保证不发给电机越界指令）
                    qf[i] = max(self.follower_lo[i], min(self.follower_hi[i], qf[i]))
        return qf, oor

    def unmap(self, q_follower):
        """从臂 → 主臂（反向，用于标定对位）"""
        ql = [0.0] * 7
        for i in range(7):
            ql[i] = self.signs[i] * (q_follower[i] - self.offsets[i])
        return ql

    def check_limits_bijection(self):
        """限位双射检查：映射后主臂限位是否落在从臂限位内（报告每关节）"""
        report = []
        if self.leader_lo is None or self.follower_lo is None:
            return report
        for i in range(7):
            lo = self.signs[i] * self.leader_lo[i] + self.offsets[i]
            hi = self.signs[i] * self.leader_hi[i] + self.offsets[i]
            if self.signs[i] < 0:
                lo, hi = hi, lo
            ok = (lo >= self.follower_lo[i] - 1e-9 and
                  hi <= self.follower_hi[i] + 1e-9)
            report.append((i, ok, lo, hi))
        return report
