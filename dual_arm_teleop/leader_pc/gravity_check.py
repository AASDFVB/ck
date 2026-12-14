#!/usr/bin/env python3
"""
主臂重力补偿验证（无交互，参数直接写在文件里）

用法：
  1. 编辑下方 PARAMS 区
  2. python3 gravity_check.py
  3. 观察：每个关节是否被托住 / 下坠 / 上飘

Ctrl+C 可随时中止——会保证失能后再退出。
"""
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
RUN_SECONDS = -1.0                          # 运行时长（秒）；-1=一直运行，Ctrl+C 停止

# ---- 重力补偿 ----
GRAVITY_COMP_ENABLE = True                  # False = 纯阻尼对照（无补偿）
BACKEND = 'pinocchio'                       # 'pinocchio'(RNEA) | 'energy'(手写)
GRAVITY_SCALE = 1.0                         # 全局补偿缩放
URDF_SIGN = [1, 1, 1, 1, 1, 1, 1]            # 位置映射符号（RViz 同向用 +1）
TAU_SIGN  = [1, 1, 1, 1, 1, 1, 1]      # 力矩输出符号（+1，实测确认）
                                            # ★ 某关节越补越坠 = 它的符号反了
AXIS_SCALE = [0.0, 1.2, 3.5, 3.1, 3.5, 0.0, 0.0]  # 各轴独立缩放（1.0=能量法全量）
                                            # （整体补偿对但某轴不够 → 调这里）
FF_TAU = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]  # 各关节附加力矩 N·m

# ---- 控制增益 ----
KP = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]    # 刚度（>0=主动保持角度，抵抗过零点失稳）
KD = [0.5, 1.5, 1.8, 1.3, 0.6, 0.4, 0.4]
#KD = [None] * 7                             # 阻尼（None=用 config 的 passive_kd）
                                            # 0.0 = 无阻尼（纯补偿，标定用，会晃）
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
            cfg['gravity_urdf_path'], URDF_SIGN, GRAVITY_SCALE, offsets,
            tau_signs=TAU_SIGN)
        print("[ok] 重力补偿已加载（能量法，位置/力矩符号独立）")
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
    fb_ok = [False] * n

    def drain():
        """非阻塞清空接收缓冲，q 实时更新（修复：原 recv 阻塞 2ms 导致 q 滞后）"""
        while True:
            r = bus.recv(timeout_ms=0)
            if r is None:
                break
            cid, data = r
            i = cid - 0x11
            if 0 <= i < n:
                q[i] = dm_mit.parse_feedback(data)['q'] - offsets[i]
                fb_ok[i] = True

    def safe_disable():
        """停止控制流 → 发失能帧 → 纯监听验证是否还在主动回话。
        幂等，任何退出路径都调用。
        判据：使能中的达妙电机每 1ms 主动回反馈；失能后不再发言。"""
        print("\n[退出] 停止控制流，等待 0.6s 让队列里的 MIT 帧发完……")
        time.sleep(0.6)          # ★ 关键：MIT 帧会把电机重新激活，必须等它们全部送完
        # 排空接收缓冲
        while True:
            try:
                if bus.recv(timeout_ms=5) is None:
                    break
            except Exception:
                break

        ser = getattr(bus, 'ser', None)
        # 慢速发失能帧（100ms 间隔），确保每条都能送达
        for _ in range(2):
            for i in range(n):
                try:
                    bus.send(i + 1, dm_mit.DISABLE_FRAME)
                    if ser is not None:
                        ser.flush()
                except Exception:
                    pass
                time.sleep(0.1)
        time.sleep(0.5)

        # 纯监听验证：电机使能时会持续回话，失能后只回几帧就安静
        frames = 0
        errs = {}
        t_end = time.time() + 1.0
        while time.time() < t_end:
            try:
                r = bus.recv(timeout_ms=10)
            except Exception:
                break
            if r is not None:
                frames += 1
                i = r[0] - 0x11
                if 0 <= i < n:
                    errs[i] = dm_mit.parse_feedback(r[1])['err']

        if not errs:
            print("✅ 失能已确认（电机不再回话）")
        elif all(v == 0 for v in errs.values()):
            print(f"✅ 失能已确认（err 全 0，共 {frames} 帧后安静）")
        else:
            print(f"❌ 仍在使能 err={errs}——请断开主臂 24V")

    try:
        # ---- 探测反馈 ----
        for _ in range(200):
            for i in range(n):
                bus.send(i + 1, dm_mit.build_mit(0, 0, 0, 0, 0))
            t = time.time()
            while time.time() - t < 0.003:
                drain()
        alive = sum(fb_ok)
        print(f"电机在线 {alive}/7")
        if alive == 0:
            print("⚠️ 主臂无反馈，检查 24V / CAN 线 / 拔插适配器")
            return 1
        if alive < 7:
            print("⚠️ 部分电机无反馈")

        q0 = list(q)
        print("起始位姿:", ' '.join(f"{v:+.3f}" for v in q0))

        # ---- 使能 ----
        for i in range(n):
            bus.send(i + 1, dm_mit.ENABLE_FRAME)
        time.sleep(0.05)

        if RUN_SECONDS > 0:
            print(f"\n开始 {RUN_SECONDS:.0f} 秒——观察每个关节是否被托住")
        else:
            print("\n开始持续重力补偿——观察每个关节是否被托住")
        print("（不碰它；Ctrl+C 可随时中止，会自动失能）\n")

        t0 = time.monotonic()
        last_disp = 0.0
        while True:
            now = time.monotonic()
            if RUN_SECONDS > 0 and now - t0 >= RUN_SECONDS:
                break
            if now - last_disp >= 0.25:
                last_disp = now
                drift = [q[i] - q0[i] for i in range(n)]
                print(f"t={now - t0:5.1f}s 漂移(rad): " +
                      ' '.join(f"{d:+7.3f}" for d in drift))
            tau = gcomp(q) if gcomp else [0.0] * n
            for i in range(n):
                t = tau[i] * AXIS_SCALE[i] + FF_TAU[i]
                t = max(-8.0, min(8.0, t))
                # KP 参考启动位置 q0：臂偏离启动角度时回正，抵抗过零点失稳
                bus.send(i + 1, dm_mit.build_mit(q0[i], 0.0, KP[i], kd[i], t))
            t_end = time.monotonic() + 0.002
            while time.monotonic() < t_end:
                drain()

        # ---- 结果 ----
        drift = [q[i] - q0[i] for i in range(n)]
        print("\n" + "=" * 64)
        if RUN_SECONDS > 0:
            print(f"{RUN_SECONDS:.0f} 秒后各关节漂移（rad）     判定")
        else:
            print("手动停止后各关节漂移（rad）     判定")
        for i, d in enumerate(drift):
            if abs(d) < 0.02:
                v = "✅ 托住"
            elif d < 0:
                v = "⬆️ 上飘（补偿过量）"   # q 减小 = 往上（FK 实测）
            else:
                v = "⬇️ 下坠（补偿不足）"   # q 增大 = 往下
            print(f"  j{i}: {d:+8.4f}   {v}")
        print("=" * 64)
        bad = [i for i, d in enumerate(drift) if abs(d) >= 0.02]
        if not bad:
            print("✅ 全部托住，重力补偿正确")
        else:
            print(f"⚠️ 需调整: {['j' + str(i) for i in bad]}")
            print("   下坠 → URDF_SIGN 取反或 AXIS_SCALE 调大；上飘 → 调小")
    finally:
        # ★ 任何路径（含 Ctrl+C / 异常）都保证失能
        safe_disable()
        try:
            bus.close()
        except Exception:
            pass
        print("[退出] 主臂已失能——会下垂，请扶住")


if __name__ == '__main__':
    sys.exit(main())
