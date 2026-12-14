#!/usr/bin/env python3
"""最小复现：完全用 config.yaml 参数 + 完全复刻 leader_teleop 的使能流程，
但不涉及串口/键盘/线程。判断是参数问题还是程序结构问题。
"""
import sys, time, math
sys.path.insert(0, '.')
import damiao_can, dm_mit, yaml, gravity_comp
from leader_teleop import find_usb_serial

cfg = yaml.safe_load(open('config.yaml', encoding='utf-8'))
off = cfg['leader_q_offset']
scale = cfg['gravity_axis_scale']
kd_all = cfg['passive_kd']
g = gravity_comp.build_gravity_comp(cfg['gravity_urdf_path'],
                                    cfg['leader_urdf_sign'],
                                    cfg['gravity_scale'], off,
                                    tau_signs=cfg['leader_tau_sign'])

pm, vm, tm = cfg['p_max'], cfg['v_max'], cfg['t_max']
print(f"用 config 参数: p_max={pm} v_max={vm} t_max={tm}")
print(f"axis_scale={scale}  passive_kd={kd_all}")

bus = damiao_can.DamiaoCanBus(find_usb_serial(0x2E88, 0x4603), 1_000_000)

q = [0.0]*7; got=[False]*7
def drain():
    while True:
        r = bus.recv(timeout_ms=0)
        if r is None: return
        i = r[0]-0x11
        if 0 <= i < 7:
            q[i] = dm_mit.parse_feedback(r[1])['q']; got[i]=True

# 复刻 leader_teleop 的使能探测
for _ in range(200):
    for i in range(7):
        bus.send(i+1, dm_mit.build_mit(0,0,0,0,0, p_max=pm, v_max=vm, t_max=tm))
    t=time.time()
    while time.time()-t < 0.003: drain()
    if all(got): break

q0 = list(q)
print(f"\n电机在线 {sum(got)}/7")
print("起始位姿:", ' '.join(f"{v:+.3f}" for v in q0))
tau0 = g(q0)
print("起始补偿τ:", ' '.join(f"{tau0[i]*scale[i]:+6.2f}" for i in range(7)))

for i in range(7):
    bus.send(i+1, dm_mit.ENABLE_FRAME)
time.sleep(0.05)

print("\n使能开始（扶住主臂，Ctrl+C 停）…\n")
t0 = time.monotonic(); last = 0
try:
    while True:
        tau = g(q)
        for i in range(7):
            t_val = max(-8.0, min(8.0, tau[i]*scale[i] + cfg['gravity_ff_tau'][i]))
            bus.send(i+1, dm_mit.build_mit(q0[i], 0.0, 0.0, kd_all[i], t_val,
                                           p_max=pm, v_max=vm, t_max=tm))
        t_end = time.monotonic() + 0.002
        while time.monotonic() < t_end: drain()
        now = time.monotonic()
        if now - last > 0.3:
            last = now
            d = [q[i]-q0[i] for i in range(7)]
            tt = g(q)
            print(f"t={now-t0:5.1f}s 漂移: " + ' '.join(f"{v:+6.3f}" for v in d))
            print(f"         τ: " + ' '.join(f"{tt[i]*scale[i]:+6.2f}" for i in range(7)))
except KeyboardInterrupt:
    pass
finally:
    for _ in range(2):
        for i in range(7): bus.send(i+1, dm_mit.DISABLE_FRAME)
        time.sleep(0.1)
    bus.close()
    print("\n[已失能]")
