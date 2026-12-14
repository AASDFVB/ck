#!/usr/bin/env python3
"""
主臂重力补偿验证（无交互，参数直接写在文件里）

用法：
  1. 编辑下方 PARAMS 区
  2. python3 gravity_check.py
  3. 观察 15 秒：每个关节是否被托住 / 下坠 / 上飘

对照实验没有按键，全部靠改参数重跑。
"""
import math
import sys
import time

import yaml

sys.path.insert(0, '.')
import damiao_can
import dm_mit
import gravity_comp
import socketcan_raw
from leader_teleop import find_usb_serial

# ==================== PARAMS（改这里）====================
RUN_SECONDS = 15.0                          # 运行时长（秒）

# ---- 重力补偿 ----
GRAVITY_COMP_ENABLE = True                  # False = 纯阻尼对照（无补偿）
GRAVITY_SCALE = 1.0                         # 全局补偿缩放
URDF_SIGN = [1, -1, 1, 1, 1, 1, 1]           # 各关节方向符号（+1/-1）
                                            # ★ 某关节越补越坠 = 它的符号反了
AXIS_SCALE = [0.0, 0.5, 0.0, 0.0, 0.0, 0.0, 0.0]  # 各轴独立缩放
                                            # （整体补偿对但某轴不够 → 调这里）
FF_TAU = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]  # 各关节附加力矩 N·m

# ---- 控制增益 ----
KP = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]    # 刚度（0 = 纯被动；有值 = 帮托）
KD = [None] * 7                             # 阻尼（None = 用 config 的 passive_kd）
# =======================================================

CFG = 'config.yaml'


def main():
    with open(CFG, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)

    n = 7
    offsets = list(cfg['leader_q_offset'])
    kd_cfg = list(cfg['passive_kd'])
    kd = [kd_cfg[i] if KD[i] is None else KD[i] for i in range(n)]

    gcomp = None
    if GRAVITY_COMP_ENABLE:
        gcomp = gravity_comp.build_gravity_comp(
            cfg['gravity_urdf_path'], URDF_SIGN, GRAVITY_SCALE, offsets)
        print(f"[ok] 重力补偿已加载")
    else:
        print("[ok] 纯阻尼模式（无重力补偿）")
    print(f"    GRAVITY_SCALE={GRAVITY_SCALE}")
    print(f"    URDF_SIGN   ={URDF_SIGN}")
    print(f"    AXIS_SCALE  ={AXIS_SCALE}")
    print(f"    FF_TAU      ={FF_TAU}")
    print(f"    KP          ={KP}")
    print(f"    KD          ={[round(v, 3) for v in kd]}")

    transport = cfg.get('can_transport', 'damiao')
    if transport == 'damiao':
        port = find_usb_serial(0x2E88, 0x4603)
        if port is None:
            raise SystemExit("❌ 未找到达妙 USB-CAN（2e88:4603）")
        bus = damiao_can.DamiaoCanBus(port, cfg.get('can_bitrate', 1_000_000))
    else:
        bus = socketcan_raw.CanBus(cfg.get('can_device', 'can0'))

    q = [0.0] * n
    q0 = [0.0] * n
    fb_ok = [False] * n
    last_fb = [0.0] * n

    def recv():
        r = bus.recv(timeout_ms=2)
        if r is None:
            return
        cid, data = r
        i = cid - 0x11
        if 0 <= i < n:
            fb = dm_mit.parse_feedback(data)
            q[i] = fb['q'] - offsets[i]
            fb_ok[i] = True
            last_fb[i] = time.monotonic()

    # 探测反馈
    for _ in range(200):
        for i in range(n):
            bus.send(i + 1, dm_mit.build_mit(0, 0, 0, 0, 0))
        t = time.time()
        while time.time() - t < 0.003:
            recv()
    alive = sum(fb_ok)
    print(f"电机在线 {alive}/7")
    if alive < 7:
        print("⚠️ 部分电机无反馈，检查主臂 24V / CAN 线")
        if alive == 0:
            bus.close()
            return 1

    q0 = list(q)
    print("起始位姿:", ' '.join(f"{v:+.3f}" for v in q0))

    # 使能
    for i in range(n):
        bus.send(i + 1, dm_mit.ENABLE_FRAME)
    time.sleep(0.05)

    print(f"\n开始 {RUN_SECONDS:.0f} 秒被动保持——观察每个关节是否被托住")
    print("（不碰它，看它自己怎么动；结束时打印漂移量）\n")

    t0 = time.monotonic()
    last_disp = 0.0
    while time.monotonic() - t0 < RUN_SECONDS:
        now = time.monotonic()
        # 500Hz 控制：kp=0 + 阻尼 + 重力前馈
        if now - last_disp >= 0.25:
            last_disp = now
            drift = [q[i] - q0[i] for i in range(n)]
            print(f"t={now - t0:5.1f}s 漂移(rad): " +
                  ' '.join(f"{d:+7.3f}" for d in drift))
        tau = gcomp(q) if gcomp else [0.0] * n
        for i in range(n):
            # 各轴缩放 × 全局缩放 后再叠加静态偏移
            t = tau[i] * AXIS_SCALE[i] + FF_TAU[i]
            t = max(-8.0, min(8.0, t))
            bus.send(i + 1, dm_mit.build_mit(q[i], 0.0, KP[i], kd[i], t))
        t_end = time.monotonic() + 0.002
        while time.monotonic() < t_end:
            recv()

    # 结果
    drift = [q[i] - q0[i] for i in range(n)]
    print("\n" + "=" * 64)
    print("15 秒后各关节漂移（rad）     判定")
    verdict = []
    for i, d in enumerate(drift):
        if abs(d) < 0.02:
            v = "✅ 托住"
        elif d < 0:
            v = "⬇️ 下坠（补偿不足）"
        else:
            v = "⬆️ 上飘（补偿过量）"
        verdict.append(v)
        print(f"  j{i}: {d:+8.4f}   {v}")
    print("=" * 64)
    if all(abs(d) < 0.02 for d in drift):
        print("✅ 全部托住，重力补偿正确")
    else:
        bad = [i for i, d in enumerate(drift) if abs(d) >= 0.02]
        print(f"⚠️ 需要调整的关节: {['j' + str(i) for i in bad]}")
        print("   调整方法：改本文件顶部 FF_TAU 对应项（下坠→加正值，上飘→减）")

    # ===== 失能退出 =====
    # 关键 1：先彻底停止控制流（不再发 MIT 帧），否则会被重新激活
    # 关键 2：每帧发完 flush 串口，确保真正送出（write 是异步的）
    print("\n[退出] 停止控制流，发送失能帧……")
    ser = getattr(bus, 'ser', None)
    for _ in range(3):
        for i in range(n):
            bus.send(i + 1, dm_mit.DISABLE_FRAME)
        if ser is not None:
            ser.flush()                     # ← 确保真正写出
        time.sleep(0.15)
    time.sleep(0.2)

    # 只收不发验证：电机失能有延迟，持续监听直到全部 err=0（最多 3 秒）
    err = {}
    t_end = time.time() + 3.0
    while time.time() < t_end:
        r = bus.recv(timeout_ms=10)
        if r is not None:
            i = r[0] - 0x11
            if 0 <= i < n:
                err[i] = dm_mit.parse_feedback(r[1])['err']
        if len(err) == n and all(v == 0 for v in err.values()):
            break

    if not err:
        print("⚠️ 失能后无反馈（适配器静默），状态未知——请自行确认或断电")
    else:
        busy = [i for i in range(n) if err.get(i) == 1]
        faults = [i for i in range(n) if err.get(i, 0) >= 8]
        if busy:
            print(f"❌ 仍在使能: {['j' + str(i) for i in busy]}")
            for _ in range(3):
                for i in busy:
                    bus.send(i + 1, dm_mit.DISABLE_FRAME)
                time.sleep(0.1)
            print("   已再次尝试失能；若仍难摆动，请断开主臂 24V")
        else:
            print(f"✅ 失能已确认（err: {[err.get(i, '?') for i in range(n)]}）")
        if faults:
            print(f"⚠️ 故障关节: {['j' + str(i) for i in faults]}")

    bus.close()
    print("\n[退出] 主臂已失能——会下垂，请扶住")
    return 0


if __name__ == '__main__':
    sys.exit(main())
