#!/usr/bin/env python3
"""j2 倍数扫描：直接在线试不同 axis_scale[2]，看哪个刚好托住。"""
import sys, time, math
sys.path.insert(0, '.')
import damiao_can, dm_mit, yaml, gravity_comp
from leader_teleop import find_usb_serial

cfg = yaml.safe_load(open('config.yaml', encoding='utf-8'))
off = cfg['leader_q_offset']
scale = list(cfg['gravity_axis_scale'])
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
print(f"当前 axis_scale = {scale}")
print("\nj2 倍数扫描（每 5 秒降一档，只看 j2 漂移）\n")

for i in range(7):
    bus.send(i+1, dm_mit.ENABLE_FRAME)
time.sleep(0.05)

candidates = [3.5, 2.5, 1.5, 1.0, 0.7]
idx = 0; cur_s2 = candidates[0]
last_switch = time.monotonic(); t0 = time.monotonic(); last = 0
try:
    while True:
        tau = g(q)
        for i in range(7):
            s = scale[i]
            if i == 2:
                s = cur_s2
            t_val = max(-8.0, min(8.0, tau[i]*s))
            bus.send(i+1, dm_mit.build_mit(q0[i], 0.0, 0.0, kd_all[i], t_val,
                                           p_max=pm,v_max=vm,t_max=tm))
        t_end = time.monotonic()+0.002
        while time.monotonic()<t_end: drain()
        now = time.monotonic()
        if now - last_switch > 5.0 and idx < len(candidates)-1:
            idx += 1; cur_s2 = candidates[idx]; last_switch = now
            print(f"\n=== axis_scale[2] → {cur_s2} ===\n")
        if now - last > 0.4:
            last = now
            tau2 = g(q)[2]
            print(f"scale[2]={cur_s2:.1f}  j2漂移={q[2]-q0[2]:+7.3f}  "
                  f"τ2={min(8.0,tau2*cur_s2):+6.2f}")
except KeyboardInterrupt:
    pass
finally:
    for _ in range(2):
        for i in range(7): bus.send(i+1, dm_mit.DISABLE_FRAME)
        time.sleep(0.1)
    bus.close()
    print("\n[已失能]")
