#!/usr/bin/env python3
"""重力补偿倍数扫描：按空格逐步提高 scale，观察臂是否被托住。
从 0.5 开始，每次 +0.5，到 3.5。找到"刚好托住"的倍数。
"""
import sys, time, math
sys.path.insert(0, '.')
import damiao_can, dm_mit, yaml, gravity_comp
from leader_teleop import find_usb_serial

cfg = yaml.safe_load(open('config.yaml', encoding='utf-8'))
off = cfg['leader_q_offset']
kd_all = cfg['passive_kd']
g = gravity_comp.build_gravity_comp(cfg['gravity_urdf_path'],
                                    cfg['leader_urdf_sign'],
                                    cfg['gravity_scale'], off,
                                    tau_signs=cfg['leader_tau_sign'])
pm, vm, tm = cfg['p_max'], cfg['v_max'], cfg['t_max']
bus = damiao_can.DamiaoCanBus(find_usb_serial(0x2E88, 0x4603), 1_000_000)

q=[0.0]*7; got=[False]*7
def drain():
    while True:
        r = bus.recv(timeout_ms=0)
        if r is None: return
        i = r[0]-0x11
        if 0 <= i < 7:
            q[i] = dm_mit.parse_feedback(r[1])['q']; got[i]=True

for _ in range(200):
    for i in range(7):
        bus.send(i+1, dm_mit.build_mit(0,0,0,0,0, p_max=pm,v_max=vm,t_max=tm))
    t=time.time()
    while time.time()-t<0.003: drain()
    if all(got): break
q0=list(q)
print("起始位姿:", ' '.join(f"{v:+.3f}" for v in q0))
print("在线性扫描 scale（统一倍率，不含 config 的 axis_scale）")
for i in range(7):
    bus.send(i+1, dm_mit.ENABLE_FRAME)
time.sleep(0.05)

scales = [0.5, 1.0, 1.5, 2.0, 2.5, 3.0]
idx = 0
cur = scales[0]
last_switch = time.monotonic()
t0 = time.monotonic(); last = 0

print(f"\n当前 scale = {cur}（每 6 秒 +0.5，Ctrl+C 停）\n")
try:
    while True:
        tau = g(q)
        for i in range(7):
            # 用统一倍率，j0/j5/j6 保持 0
            s = cur if i in (1,2,3,4) else 0.0
            t_val = max(-8.0, min(8.0, tau[i]*s))
            bus.send(i+1, dm_mit.build_mit(q0[i], 0.0, 0.0, kd_all[i], t_val,
                                           p_max=pm,v_max=vm,t_max=tm))
        t_end = time.monotonic()+0.002
        while time.monotonic()<t_end: drain()
        now = time.monotonic()
        # 每 6 秒升一档
        if now - last_switch > 6.0 and idx < len(scales)-1:
            idx += 1; cur = scales[idx]; last_switch = now
            print(f"\n=== scale → {cur} ===\n")
        if now - last > 0.4:
            last = now
            d = [q[i]-q0[i] for i in range(7)]
            tt = g(q)
            print(f"scale={cur:.1f} 漂移: " + ' '.join(f"{v:+6.2f}" for v in d)
                  + f" | τ2={tt[2]*cur:+5.2f}")
except KeyboardInterrupt:
    pass
finally:
    for _ in range(2):
        for i in range(7): bus.send(i+1, dm_mit.DISABLE_FRAME)
        time.sleep(0.1)
    bus.close()
    print("\n[已失能]")
