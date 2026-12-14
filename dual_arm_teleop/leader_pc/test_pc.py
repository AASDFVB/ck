#!/usr/bin/env python3
"""
PC 端单元测试：dm_mit / serial_proto / mapper / follower_gate。
含跨语言一致性：MIT 编码结果与固件 C 代码（host_test/test_runner.c）的
锁定向量逐字节比对。
"""
import math
import sys

sys.path.insert(0, '.')
import dm_mit
import follower_gate
import gravity_comp
import mapper
import serial_proto

PASS = 0
FAIL = 0


def check(cond, msg):
    global PASS, FAIL
    if cond:
        PASS += 1
    else:
        FAIL += 1
        print(f"FAIL: {msg}")


def check_near(a, b, eps, msg):
    check(abs(a - b) <= eps, f"{msg}: {a} vs {b}")


def test_dm_mit():
    # 与固件 C 测试锁定向量的跨语言比对：
    # p=0,v=0,kp=250,kd=2.5,tau=0, P_MAX=12.5,V_MAX=30,T_MAX=10
    f = dm_mit.build_mit(0.0, 0.0, 250.0, 2.5, 0.0)
    check(f == bytes([0x80, 0x00, 0x80, 0x08, 0x00, 0x80, 0x08, 0x00]),
          f"MIT 中点向量与 C 固件不一致: {f.hex()}")
    # 端点夹取
    f = dm_mit.build_mit(100.0, 1000.0, 1000.0, 100.0, 100.0)
    check(f == bytes([0xFF] * 8), f"MIT 端点夹取错误: {f.hex()}")
    # 反馈解码（与 C 测试同帧）：id=1, err=1, p=0, v=0, t=0, 40℃, 50℃
    fb = dm_mit.parse_feedback(bytes([0x11, 0x80, 0x00, 0x80, 0x08, 0x00, 40, 50]))
    check(fb['err'] == 1 and fb['t_mos'] == 40 and fb['t_rot'] == 50, "反馈解码头")
    check_near(fb['q'], 0.0, 0.001, "反馈位置")
    check_near(fb['dq'], 0.0, 0.01, "反馈速度")
    check_near(fb['tau'], 0.0, 0.05, "反馈力矩")
    # 使能/失能帧
    check(dm_mit.ENABLE_FRAME[7] == 0xFC and dm_mit.DISABLE_FRAME[7] == 0xFD,
          "使能/失能帧")


def test_serial_proto():
    check(serial_proto.crc16(b"123456789") == 0x29B1, "CRC16 已知向量")
    frame = serial_proto.build_frame(serial_proto.CMD_ENABLE, 3, b'\x7f')
    p = serial_proto.StreamParser()
    done = None
    for b in frame:
        done = p.feed(b)
    check(done == (serial_proto.CMD_ENABLE, 3, b'\x7f'), "帧往返")
    check(p.crc_ok == 1, "CRC 通过计数")
    # 噪声重同步
    p = serial_proto.StreamParser()
    done = None
    for b in b'\x00\x55\x13':
        p.feed(b)
    for b in frame:
        done = p.feed(b)
    check(done is not None, "噪声后重同步")
    # 坏 CRC 丢弃
    p = serial_proto.StreamParser()
    bad = bytearray(frame)
    bad[-1] ^= 0xFF
    done = None
    for b in bad:
        done = p.feed(b)
    check(done is None and p.crc_bad == 1, "坏 CRC 丢弃")
    # STATUS 解析
    payload = bytes([serial_proto.ARM_DISABLED, 0, 0x04]) + b'\x00' * 63
    st = serial_proto.parse_status(payload)
    check(st and st['state'] == 0 and len(st['joints']) == 7, "STATUS 解析")
    # SET_TARGET 打包
    tgt = serial_proto.pack_set_target(0, [0.1] * 7)
    check(len(tgt) == 1 + 28, "SET_TARGET 打包长度")


def test_mapper():
    signs = [-1, -1, -1, 1, 1, 1, -1]
    offsets = [0.0] * 7
    m = mapper.MirrorMapper(signs, offsets)
    qf, oor = m.map([0.5, -0.2, 0.3, 0.1, -0.4, 0.2, 0.6])
    check(qf[0] == -0.5 and qf[3] == 0.1 and qf[6] == -0.6, "映射符号")
    check(oor == 0, "无越界")
    # 往返
    ql = m.unmap(qf)
    check(all(abs(a - b) < 1e-9 for a, b in zip(ql, [0.5, -0.2, 0.3, 0.1, -0.4, 0.2, 0.6])),
          "映射往返")
    # 越界硬夹 + 上报
    m2 = mapper.MirrorMapper(signs, offsets,
                             follower_lo=[-1.0] * 7, follower_hi=[1.0] * 7)
    qf, oor = m2.map([2.0] + [0.0] * 6)
    check(qf[0] == -1.0 and (oor & 1), "越界硬夹与上报")


def test_gate():
    g = follower_gate.FollowerGate()
    check(g.state == g.IDLE, "初始 IDLE")
    g.enable([0.0] * 7)
    check(g.state == g.ALIGNING, "使能 → ALIGNING")
    # 限速：1 周期 10ms，align 0.15 → step=0.0015
    t, s = g.step([1.0] * 7, [0.0] * 7, 0.01)
    check(abs(t[0] - 0.0015) < 1e-9, "对齐限速")
    g.mark_target()
    # 跑 1s 对齐
    for _ in range(100):
        t, s = g.step([0.01] * 7, [0.0] * 7, 0.01)
        g.mark_target()
    check(s == g.FOLLOWING, "对齐收敛 → FOLLOWING")
    # 越界锁停
    t, s = g.step([10.0] + [0.0] * 6, [0.0] * 7, 0.01, out_of_range_mask=1)
    check(s == g.STOPPED and g.stop_reason == 'leader_out_of_range', "越界锁停")
    # reset
    g.reset_stop([0.0] * 7)
    check(g.state == g.ALIGNING, "复位 → ALIGNING")
    # 看门狗 HOLD：标记后 1s 不标 → step → HOLDING，目标保持不动
    g.state = g.FOLLOWING
    g.mark_target()
    import time
    g.last_target_time = time.monotonic() - 1.0
    held = list(g.target)  # reset 后应为 [0]*7
    t, s = g.step([0.5] * 7, [0.0] * 7, 0.01)
    check(s == g.HOLDING, "目标过期 → HOLDING")
    check(t == held, "HOLDING 保持不动")
    # 目标恢复新鲜 → 回到 FOLLOWING
    g.mark_target()
    t, s = g.step([0.5] * 7, [0.0] * 7, 0.01)
    check(s == g.FOLLOWING, "新鲜目标 → 恢复 FOLLOWING")


def test_gravity():
    import os
    import tempfile

    # 1) 解析单摆：1 关节绕 x 轴，连杆质心 (0, 0.5, 0)，m=1
    #    U = m·g·0.5·sin q → τ_comp = 0.5·g·cos q
    pend = """<?xml version="1.0"?>
<robot name="pend">
  <link name="base"/>
  <link name="l1">
    <inertial><origin xyz="0 0.5 0"/><mass value="1.0"/></inertial>
  </link>
  <joint name="j0" type="revolute">
    <origin xyz="0 0 0"/><parent link="base"/><child link="l1"/>
    <axis xyz="1 0 0"/><limit lower="-3.14" upper="3.14"/>
  </joint>
</robot>"""
    fd, path = tempfile.mkstemp(suffix='.urdf')
    os.write(fd, pend.encode())
    os.close(fd)
    m = gravity_comp.ArmModel(path)
    os.unlink(path)
    check(m.n == 1, "单摆关节数")
    t0 = m.gravity_torque([0.0])[0]
    check_near(t0, 0.5 * 9.81, 1e-6, "单摆 q=0 解析解")
    t1 = m.gravity_torque([math.pi / 2])[0]
    check_near(t1, 0.0, 1e-9, "单摆 q=π/2 解析解")

    # 2) 完整主臂模型：与有限差分 ∂U/∂q 数值比对
    zhubi = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                         'zhubi_urdf', 'urdf', 'v22_4310_urdf.urdf')
    if not os.path.exists(zhubi):
        zhubi = '/home/ubuntu-24-04/ck/zhubi_urdf/urdf/v22_4310_urdf.urdf'
    check(os.path.exists(zhubi), f"主臂 URDF 存在: {zhubi}")
    arm = gravity_comp.ArmModel(zhubi)
    check(arm.n == 7, f"主臂关节数 {arm.n}")
    for pose in ([0.0] * 7,
                 [0.3, 0.5, -0.8, 0.2, -0.4, 0.6, -0.2],
                 [-1.0, 1.5, -2.5, 0.5, -1.0, 1.0, -0.5]):
        tau = arm.gravity_torque(pose)
        delta = 1e-6
        for i in range(7):
            qp = pose[:]; qp[i] += delta
            qm = pose[:]; qm[i] -= delta
            num = (arm.potential_energy(qp) - arm.potential_energy(qm)) / (2 * delta)
            check(abs(tau[i] - num) <= 1e-3 * max(1.0, abs(num)),
                  f"FD 数值比对 pose={pose[:2]} joint{i}: "
                  f"解析={tau[i]:.5f} 数值={num:.5f}")
    # 3) 打印零位补偿力矩（记录用）
    g0 = arm.gravity_torque([0.0] * 7)
    print("主臂零位重力补偿力矩 (Nm):",
          ' '.join(f"{v:+7.3f}" for v in g0))
    check(all(abs(v) < 15.0 for v in g0), "零位力矩量级合理")

    # 4) 零位偏移语义：comp(0) == model(q_urdf=sign·offset)
    off = [0.1, -0.2, 0.3, -0.4, 0.5, -0.6, 0.7]
    comp = gravity_comp.build_gravity_comp(zhubi, [1.0] * 7, 1.0, off)
    tau_off = comp([0.0] * 7)
    tau_ref = arm.gravity_torque(off)
    check(all(abs(a - b) < 1e-9 for a, b in zip(tau_off, tau_ref)),
          "leader_q_offset 语义正确")

    # 5) Pinocchio 后端与手写能量法数值等价（多姿态 × 多符号组合）
    try:
        import random
        random.seed(42)
        cases = [
            ([1.0] * 7, [0.0] * 7),
            ([1.0] * 7, off),
            ([1, -1, 1, 1, 1, 1, -1], off),   # 混合符号
            ([-1.0] * 7, off),                 # 全反
        ]
        max_err = 0.0
        for signs, offsets in cases:
            c_energy = gravity_comp.build_gravity_comp(zhubi, signs, 1.0, offsets)
            c_pin = gravity_comp.build_gravity_comp_pin(zhubi, signs, 1.0, offsets)
            check(getattr(c_pin, 'backend', '') == 'pinocchio', "后端标记为 pinocchio")
            for _ in range(6):
                q = [random.uniform(-1.2, 1.2) for _ in range(7)]
                e = c_energy(q)
                p = c_pin(q)
                max_err = max(max_err, max(abs(a - b) for a, b in zip(e, p)))
        check(max_err < 1e-9,
              f"Pinocchio 与能量法等价（max err={max_err:.2e} Nm）")

        # 6) 重力向量可配：重力置零时补偿应为 0
        c0 = gravity_comp.build_gravity_comp_pin(
            zhubi, [1.0] * 7, 1.0, [0.0] * 7, gravity=(0.0, 0.0, 0.0))
        check(all(abs(v) < 1e-12
                  for v in c0([0.3, -0.5, 0.2, 0.4, -0.1, 0.2, 0.0])),
              "重力置零后补偿为 0")
    except ImportError:
        print("  [skip] 未安装 pinocchio，跳过后端等价性测试")


if __name__ == '__main__':
    test_dm_mit()
    test_serial_proto()
    test_mapper()
    test_gate()
    test_gravity()
    print(f"PASS {PASS}  FAIL {FAIL}")
    sys.exit(1 if FAIL else 0)
