#!/usr/bin/env python3
"""实时打印 j1 角度 + 补偿力矩 τ。

只轮询 j1（其他关节缓存），避免 7 电机并发导致读数卡死。
"""
import sys, time, math
sys.path.insert(0, '.')
import damiao_can, dm_mit, yaml, gravity_comp
from leader_teleop import find_usb_serial

cfg = yaml.safe_load(open('config.yaml', encoding='utf-8'))
off = cfg['leader_q_offset']
g = gravity_comp.build_gravity_comp(cfg['gravity_urdf_path'],
                                    cfg['leader_urdf_sign'], 1.0, off,
                                    tau_signs=cfg['leader_tau_sign'])

bus = damiao_can.DamiaoCanBus(find_usb_serial(0x2E88, 0x4603), 1_000_000)

# 先读全 7 个关节作为缓存
q = [0.0] * 7
got = [False] * 7
t = time.time()
while time.time() - t < 1.0 and not all(got):
    for i in range(7):
        bus.send(i + 1, dm_mit.build_mit(0, 0, 0, 0, 0))
    r = bus.recv(timeout_ms=3)
    if r:
        i = r[0] - 0x11
        if 0 <= i < 7:
            q[i] = dm_mit.parse_feedback(r[1])['q']
            got[i] = True

print("实时监控 j1 角度 + τ（转 j1 观察变号，Ctrl+C 退出）")
print(f"{'角度(°)':>9} {'角度(rad)':>9} {'τ_j1(Nm)':>9}")
try:
    while True:
        # 只轮询 j1（ID=2，can_id=18），其他关节用缓存
        bus.send(2, dm_mit.build_mit(0, 0, 0, 0, 0))
        r = bus.recv(timeout_ms=5)
        if r:
            cid, data = r
            if cid == 18:
                q[1] = dm_mit.parse_feedback(data)['q']
                tau = g(q)
                print(f"{math.degrees(q[1]):+9.1f} {q[1]:+9.4f} {tau[1]:+9.3f}")
except KeyboardInterrupt:
    pass
finally:
    bus.close()
    print("[退出]")
